#include "PxWorld.h"
#include "MeshStore.h"
#include "Simulation.h"
#include <algorithm>
#include <mutex>

namespace GPhysics::Detail {
using namespace physx;

struct PhysXContext {
    PxDefaultAllocator Allocator;
    PxDefaultErrorCallback Errors;
    PxOwner<PxFoundation> Foundation;
    PxOwner<PxPhysics> SDK;
};

PxPhysics &Physics(PhysXContext &context) { return *context.SDK; }

// Foundation is process-wide. Serialize both ends of the last-release/next-create
// transition, including independent import jobs that never create a scene.
std::shared_ptr<PhysXContext> AcquirePhysX(std::string &error) {
    static std::mutex mutex;
    static std::unique_ptr<PhysXContext> context;
    static size_t leases = 0;
    std::unique_lock lock(mutex);
    if (!context) {
        auto owner = std::make_unique<PhysXContext>();
        owner->Foundation.reset(PxCreateFoundation(PX_PHYSICS_VERSION, owner->Allocator, owner->Errors));
        if (!owner->Foundation) {
            error = "PhysX CPU foundation creation failed";
            return {};
        }
        owner->SDK.reset(PxCreatePhysics(PX_PHYSICS_VERSION, *owner->Foundation, PxTolerancesScale{}));
        if (!owner->SDK) {
            error = "PhysX CPU SDK creation failed";
            return {};
        }
        context = std::move(owner);
    }
    ++leases;
    auto *ptr = context.get();
    lock.unlock();
    return {ptr, [](PhysXContext *) {
        std::lock_guard guard(mutex);
        if (--leases == 0)
            context.reset();
    }};
}

std::unique_ptr<WorldBackend> CreatePhysXWorld(NativeCache *cache, std::string &error) {
    auto context = AcquirePhysX(error);
    if (!context)
        return {};
    auto world = std::make_unique<PxWorld>(std::move(context), cache);
    if (!world->Sim->EnsureRegion({}, error))
        return {};
    return world;
}

PxWorld::PxWorld(std::shared_ptr<PhysXContext> context, NativeCache *cache)
    : Context(std::move(context)), LocalCache(cache ? nullptr : std::make_unique<MeshStore>()),
      Cache(cache ? static_cast<MeshStore *>(cache) : LocalCache.get()),
      Sim(std::make_unique<Simulation>(Physics(*Context))) {}

PxWorld::~PxWorld() {
    // Scenes own static proxies that share shapes with the detached templates.
    Sim.reset();
}

namespace {
// PhysX propagates every material to every scene, even if a given region
// never uses it. Share immutable values, never collider or shape identity.
std::shared_ptr<PxMaterial> AcquireMaterial(PxWorld &world, const Material &surface) {
    const MaterialKey key{surface.Friction, surface.Restitution, surface.FrictionCombine, surface.RestitutionCombine};
    if (auto it = world.Materials.find(key); it != world.Materials.end())
        return it->second.lock();

    // Keep PhysX's float multiply combine and intermediate impulses finite.
    const float friction = std::min(surface.Friction, 1.e8f);
    auto *native = Physics(*world.Context).createMaterial(friction, friction, surface.Restitution);
    if (!native)
        return {};
    native->setFrictionCombineMode(static_cast<PxCombineMode::Enum>(surface.FrictionCombine));
    native->setRestitutionCombineMode(static_cast<PxCombineMode::Enum>(surface.RestitutionCombine));
    // Only attached shapes hold strong references. Failed registration and
    // removal of the last user also retire the lookup entry.
    std::shared_ptr<PxMaterial> material(native, [&world, key](PxMaterial *value) {
        world.Materials.erase(key);
        value->release();
    });
    world.Materials.emplace(key, material);
    return material;
}

bool Attach(PxWorld &world, PxBody &body, Shape &leaf, std::string &error) {
    PxGeometryHolder geometry;
    PxTransform local(ToPx(leaf.LocalPose.Position), ToPx(leaf.LocalPose.Rotation));
    std::shared_ptr<const NativeMesh> cooked;
    switch (leaf.Type) {
    case ShapeType::Box:
        geometry.storeAny(PxBoxGeometry(ToPx(leaf.HalfExtents)));
        break;
    case ShapeType::Sphere:
        geometry.storeAny(PxSphereGeometry(leaf.Radius));
        break;
    case ShapeType::Capsule:
        if (leaf.HalfHeight == 0)
            geometry.storeAny(PxSphereGeometry(leaf.Radius));
        else {
            geometry.storeAny(PxCapsuleGeometry(leaf.Radius, leaf.HalfHeight));
            local.q = (local.q * PxQuat(PxHalfPi, PxVec3(0,0,1))).getNormalized();
        }
        break;
    default: {
        const bool convex = leaf.Type == ShapeType::ConvexHull;
        const auto *native = BackendAccess::Prepared(leaf, PhysicsBackend::PhysX);
        Vector3 scale{1,1,1};
        if (native)
            scale = leaf.MeshScale;
        else {
            cooked = world.Cache->Cook(*leaf.Mesh, convex, error);
            native = cooked.get();
            if (!native)
                return false;
        }
        if (convex) {
            auto *mesh = PhysXConvexForScale(*native, scale, error);
            if (!mesh)
                return false;
            geometry.storeAny(PxConvexMeshGeometry(mesh, PxMeshScale(ToPx(scale).abs())));
        } else {
            auto *mesh = static_cast<const PxTriangleMesh *>(native->Native());
            geometry.storeAny(PxTriangleMeshGeometry(const_cast<PxTriangleMesh *>(mesh), PxMeshScale(ToPx(scale))));
        }
        break;
    }
    }
    auto material = AcquireMaterial(world, leaf.Surface);
    if (!material) {
        error = "PhysX cannot create a material";
        return false;
    }
    PxOwner<PxShape> shape(Physics(*world.Context).createShape(geometry.any(), *material, false, PxShapeFlag::eSIMULATION_SHAPE));
    if (!shape) {
        error = "PhysX cannot create the requested collider";
        return false;
    }
    const auto &settings = body.Settings;
    const uint32_t flags = (settings.Motion == MotionType::Dynamic ? Dynamic : 0u) |
                           (leaf.Trigger ? Sensor : 0u) | (settings.Continuous ? Continuous : 0u);
    shape->setSimulationFilterData(PxFilterData(1u << leaf.Layer, leaf.Mask, flags, 0));
    shape->setLocalPose(local);
    shape->userData = &leaf;
    if (!body.Actor->attachShape(*shape)) {
        error = "PhysX cannot attach collider to body";
        return false;
    }
    body.Shapes.push_back({shape.get(), std::move(material)});
    leaf.Mesh = nullptr;
    leaf.PreparedMesh = nullptr;
    return true;
}

PxVec3 Masked(PxVec3 v, unsigned mask) {
    return {mask & 1 ? v.x : 0, mask & 2 ? v.y : 0, mask & 4 ? v.z : 0};
}

void Velocity(PxBody &body, PxVec3 linear, PxVec3 angular) {
    auto &s = body.Settings;
    s.LinearVelocity = FromPx(Masked(linear, s.AllowedDOFs));
    s.AngularVelocity = FromPx(Masked(angular, s.AllowedDOFs >> 3));
    if (s.Motion == MotionType::Dynamic && s.AllowedDOFs) {
        auto &actor = static_cast<PxRigidDynamic &>(*body.Actor);
        actor.setLinearVelocity(ToPx(s.LinearVelocity));
        actor.setAngularVelocity(ToPx(s.AngularVelocity));
    }
}
} // namespace

void PxWorld::InvalidateBodies(MotionType motion) {
    Sim->InvalidateBodies(motion);
    Leaves.clear();
}

bool PxWorld::PutBody(const BodySettings &settings, std::string &error) {
    auto &sdk = Physics(*Context);
    PxBody body;
    body.Settings = settings;
    const bool fixed = settings.Motion == MotionType::Static;
    if (fixed)
        body.Actor.reset(sdk.createRigidStatic(PxTransform(PxIdentity)));
    else
        body.Actor.reset(sdk.createRigidDynamic(PxTransform(PxIdentity)));
    if (!body.Actor) {
        error = "PhysX cannot allocate rigid actor";
        return false;
    }
    const bool driven = settings.Motion == MotionType::Kinematic || !settings.AllowedDOFs;
    if (!fixed && driven)
        static_cast<PxRigidDynamic &>(*body.Actor).setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
    for (auto &leaf : body.Settings.Shapes)
        if (!Attach(*this, body, leaf, error))
            return false;
    if (!fixed) {
        auto &actor = static_cast<PxRigidDynamic &>(*body.Actor);
        if (!driven) {
            if (body.Shapes.empty()) {
                actor.setMass(settings.Mass);
                actor.setMassSpaceInertiaTensor(PxVec3(settings.Mass));
            } else if (!PxRigidBodyExt::setMassAndUpdateInertia(actor, settings.Mass)) {
                error = "PhysX cannot compute rigid body inertia";
                return false;
            }
            actor.setRigidDynamicLockFlags(PxRigidDynamicLockFlags(PxU8(~settings.AllowedDOFs & 63)));
            actor.setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD, settings.Continuous);
            actor.setActorFlag(PxActorFlag::eDISABLE_GRAVITY, settings.GravityFactor != 1);
            actor.setAngularDamping(settings.AngularDamping);
            actor.setLinearDamping(settings.LinearDamping);
            if (!settings.AllowSleeping)
                actor.setSleepThreshold(0);
        }
        Velocity(body, ToPx(settings.LinearVelocity), ToPx(settings.AngularVelocity));
    } else {
        body.Settings.LinearVelocity = {};
        body.Settings.AngularVelocity = {};
    }
    RemoveBody(settings.Key);
    Bodies.emplace(settings.Key, std::move(body));
    InvalidateBodies(settings.Motion);
    return true;
}

void PxWorld::RemoveBody(uint64_t key) {
    auto it = Bodies.find(key);
    if (it != Bodies.end()) {
        Sim->Forget(it->second);
        InvalidateBodies(it->second.Settings.Motion);
        Bodies.erase(it);
    }
}

bool PxWorld::ContainsBody(uint64_t key) const { return Bodies.contains(key); }
MeshCookStatistics PxWorld::GetMeshCookStatistics() const { return Cache->GetStatistics(); }

bool PxWorld::GetBodyState(uint64_t key, BodyState &state) const {
    auto it = Bodies.find(key);
    if (it == Bodies.end())
        return false;
    const auto &body = it->second;
    const auto &s = body.Settings;
    state = {s.Transform, s.LinearVelocity, s.AngularVelocity,
             s.Motion != MotionType::Static && (!body.Actor->getScene() ||
                !static_cast<const PxRigidDynamic &>(*body.Actor).isSleeping())};
    return true;
}

bool PxWorld::SetPose(uint64_t key, const WorldPose &pose, bool kinematic, float delta) {
    auto it = Bodies.find(key);
    if (it == Bodies.end())
        return false;
    auto &body = it->second;
    auto &s = body.Settings;
    if (kinematic && delta > 0 && s.AllowedDOFs && s.Motion != MotionType::Static) {
        const auto &a = s.Transform.Position, &b = pose.Position;
        const PxVec3 linear(float((b.X-a.X)/delta), float((b.Y-a.Y)/delta), float((b.Z-a.Z)/delta));
        PxQuat q = ToPx(pose.Rotation) * ToPx(s.Transform.Rotation).getConjugate();
        if (q.w < 0)
            q = -q;
        float angle;
        PxVec3 axis;
        q.toRadiansAndUnitAxis(angle, axis);
        if (!linear.isFinite() || !std::isfinite(angle/delta))
            return false;
        Velocity(body, linear, axis*(angle/delta));
        if (s.Motion == MotionType::Kinematic)
            body.Target = KinematicTarget{pose, delta};
    } else {
        Sim->Forget(body);
        s.Transform = pose;
        body.CancelTarget();
        if (s.Motion == MotionType::Static)
            InvalidateBodies(s.Motion);
        else
            RefreshMoving = true;
    }
    return true;
}

bool PxWorld::SetVelocity(uint64_t key, Vector3 linear, Vector3 angular) {
    auto it = Bodies.find(key);
    if (it == Bodies.end() || it->second.Settings.Motion == MotionType::Static)
        return false;
    it->second.Target.reset();
    Velocity(it->second, ToPx(linear), ToPx(angular));
    return true;
}

bool PxWorld::AddForce(uint64_t key, Vector3 value, bool impulse) {
    auto it = Bodies.find(key);
    if (it == Bodies.end() || it->second.Settings.Motion != MotionType::Dynamic)
        return false;
    auto &body = it->second;
    const auto &s = body.Settings;
    if (!s.AllowedDOFs || value == Vector3{})
        return true;
    if (impulse)
        Velocity(body, ToPx(s.LinearVelocity) + ToPx(value)/s.Mass, ToPx(s.AngularVelocity));
    else
        body.Force = FromPx(ToPx(body.Force) + ToPx(value));
    return true;
}

bool PxWorld::AddTorque(uint64_t key, Vector3 value, bool impulse) {
    auto it = Bodies.find(key);
    if (it == Bodies.end() || it->second.Settings.Motion != MotionType::Dynamic)
        return false;
    auto &body = it->second;
    const auto &s = body.Settings;
    if (!s.AllowedDOFs || value == Vector3{})
        return true;
    if (impulse) {
        auto &actor = static_cast<PxRigidDynamic &>(*body.Actor);
        const auto rotation = ToPx(s.Transform.Rotation) * actor.getCMassLocalPose().q;
        const auto change = rotation.rotate(rotation.rotateInv(ToPx(value)).multiply(actor.getMassSpaceInvInertiaTensor()));
        Velocity(body, ToPx(s.LinearVelocity), ToPx(s.AngularVelocity) + change);
    } else
        body.Torque = FromPx(ToPx(body.Torque) + ToPx(value));
    return true;
}

void PxWorld::SetGravity(Vector3 value) { Gravity = value; }

bool PxWorld::Step(float delta, std::vector<Contact> &events, std::string &error) {
    RefreshMoving = true;
    return Sim->Step(*this, delta, events, error);
}
} // namespace GPhysics::Detail
