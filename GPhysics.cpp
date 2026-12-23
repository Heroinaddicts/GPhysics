#include "Backend.h"
#include "MeshCooking.h"
#include "MeshShapeCache.h"
#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <thread>
#include <type_traits>
#if defined(JPH_PLATFORM_MACOS)
#include <cstdio>
#include <pthread.h>
#endif

namespace {
static_assert(std::is_same_v<JPH::Real, double>, "GPhysics needs a double-precision Jolt build");
std::mutex JoltLifetimeMutex;
unsigned JoltOwners = 0;
void AcquireJolt() {
    std::lock_guard<std::mutex> guard(JoltLifetimeMutex);
    if (JoltOwners++ == 0) {
        JPH::RegisterDefaultAllocator();
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    }
}
void ReleaseJolt() {
    std::lock_guard<std::mutex> guard(JoltLifetimeMutex);
    if (--JoltOwners == 0) {
        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;
    }
}
JPH::Vec3 Vector(GPhysics::Vector3 v) {
    return {v.X, v.Y, v.Z};
}
JPH::RVec3 Position(GPhysics::WorldPoint p) {
    return {p.X, p.Y, p.Z};
}
GPhysics::WorldPoint Position(JPH::RVec3Arg p) {
    return {p.GetX(), p.GetY(), p.GetZ()};
}
JPH::Quat Rotation(GPhysics::Quaternion v) {
    return {v.X, v.Y, v.Z, v.W};
}
GPhysics::Vector3 Vector(JPH::Vec3Arg v) {
    return {v.GetX(), v.GetY(), v.GetZ()};
}
GPhysics::Quaternion Rotation(JPH::QuatArg v) {
    return {v.GetX(), v.GetY(), v.GetZ(), v.GetW()};
}
using GPhysics::Detail::Finite;
using GPhysics::Detail::ValidPose;
class BroadLayers final : public JPH::BroadPhaseLayerInterface {
  public:
    JPH::uint GetNumBroadPhaseLayers() const override {
        return 2;
    }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
        return JPH::BroadPhaseLayer(layer == 0 ? 0 : 1);
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
        return layer.GetValue() == 0 ? "Static" : "Moving";
    }
#endif
};
class BroadFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
  public:
    bool ShouldCollide(JPH::ObjectLayer object, JPH::BroadPhaseLayer broad) const override {
        return object != 2 && (object != 0 || broad.GetValue() == 1);
    }
};
class PairFilter final : public JPH::ObjectLayerPairFilter {
  public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
        return a != 2 && b != 2 && (a != 0 || b != 0);
    }
};
} // namespace

namespace GPhysics::Detail {
void AcquireMeshBackend() { AcquireJolt(); }
void ReleaseMeshBackend() { ReleaseJolt(); }
}
namespace GPhysics {
struct JoltMeshCache final : Detail::NativeCache {
    struct Lease {
        Lease() { AcquireJolt(); }
        ~Lease() { ReleaseJolt(); }
    } Lifetime;
    Detail::MeshShapeCache Shapes;
    explicit JoltMeshCache(std::size_t budget) : Shapes(budget) {}
};

std::unique_ptr<Detail::NativeCache> Detail::JoltCache(size_t budget) {
    return std::make_unique<JoltMeshCache>(budget);
}

class JoltWorld final : public Detail::WorldBackend {
    struct Impl;
    Impl *_Impl = nullptr;

  public:
    ~JoltWorld() override;
    bool Initialize(std::string &, Detail::NativeCache *);
    bool PutBody(const BodySettings &, std::string &) override;
    void RemoveBody(uint64_t) override;
    bool ContainsBody(uint64_t) const override;
    MeshCookStatistics GetMeshCookStatistics() const override;
    bool GetBodyState(uint64_t, BodyState &) const override;
    bool SetPose(uint64_t, const WorldPose &, bool, float) override;
    bool SetVelocity(uint64_t, Vector3, Vector3) override;
    bool AddForce(uint64_t, Vector3, bool) override;
    bool AddTorque(uint64_t, Vector3, bool) override;
    void SetGravity(Vector3) override;
    bool Step(float, std::vector<Contact> &, std::string &) override;
    bool Sweep(uint64_t, Vector3d, double &, std::string &) const override;
    bool CastShape(const QueryShape &, Vector3d, uint32_t, bool, std::vector<ShapeHit> &,
                   std::string &, std::span<const uint64_t>) const override;
    bool Raycast(WorldPoint, Vector3d, uint32_t, bool, RayHit &, const std::vector<uint64_t> &) const override;
};

std::unique_ptr<Detail::WorldBackend> Detail::CreateJoltWorld(NativeCache *cache, std::string &error) {
    auto world = std::make_unique<JoltWorld>();
    if (!world->Initialize(error, cache))
        return {};
    return world;
}

struct JoltWorld::Impl final : public JPH::ContactListener {
    template<class Base> struct QueryCollector;
    struct BodyRecord {
        JPH::BodyID ID;
        BodySettings Settings;
    };
    struct RawKey {
        uint32_t FirstBody = 0, SecondBody = 0, FirstShape = 0, SecondShape = 0;
        bool operator<(const RawKey &other) const {
            return std::tie(FirstBody, SecondBody, FirstShape, SecondShape) <
                   std::tie(other.FirstBody, other.SecondBody, other.FirstShape, other.SecondShape);
        }
    };
    struct RawEvent {
        RawKey Key;
        Contact Value;
        bool Removed = false;
    };
    BroadLayers Layers;
    BroadFilter Broad;
    PairFilter Pairs;
    JPH::PhysicsSystem Physics;
    JPH::TempAllocatorImpl Temporary{16 * 1024 * 1024};
    static int WorkerCount() {
        return static_cast<int>(std::min(8u, std::max(1u, std::thread::hardware_concurrency()) - 1));
    }
#if defined(JPH_PLATFORM_MACOS)
    JPH::JobSystemThreadPool Jobs;
#else
    JPH::JobSystemThreadPool Jobs{JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, WorkerCount()};
#endif
    Detail::MeshShapeCache LocalMeshCache;
    Detail::MeshShapeCache &MeshCache;
    std::map<uint64_t, BodyRecord> Bodies;
    // Jolt's MoveKinematic sets a persistent velocity. Track only finite
    // targets so ordinary velocity-driven bodies need no per-step work.
    std::map<JPH::BodyID, Detail::KinematicTarget> KinematicTargets;
    std::map<uint64_t, Shape> PrimitiveShapes;
    std::mutex EventMutex;
    std::vector<RawEvent> Pending;
    std::map<RawKey, Contact> RawContacts;
    std::map<std::pair<uint64_t, uint64_t>, Contact> Contacts;
    std::atomic<bool> Overflow{false};
    bool Initialized = false;
    explicit Impl(Detail::MeshShapeCache *meshCookCache)
        : MeshCache(meshCookCache ? *meshCookCache : LocalMeshCache) {
#if defined(JPH_PLATFORM_MACOS)
        // Jolt names its workers on Windows and Linux. macOS requires self-naming.
        Jobs.SetThreadInitFunction([](int index) {
            char name[32];
            std::snprintf(name, sizeof(name), "Worker %d", index + 1);
            pthread_setname_np(name);
        });
        Jobs.Init(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, WorkerCount());
#endif
        Pending.reserve(65536);
        Physics.Init(32768, 0, 65536, 32768, Layers, Broad, Pairs);
        Physics.SetContactListener(this);
        Initialized = true;
    }
    const Shape *FindShape(const JPH::Body &body, JPH::SubShapeID id) const {
        const auto owner = Bodies.find(body.GetUserData());
        return owner == Bodies.end() ? nullptr : FindShape(owner->second, body.GetShape(), id);
    }
    static const Shape *FindShape(const BodyRecord &owner, const JPH::Shape *root, JPH::SubShapeID id) {
        const auto &shapes = owner.Settings.Shapes;
        if (shapes.empty())
            return nullptr;
        if (shapes.size() == 1)
            return &shapes.front();

        // Compound metadata stores the owner's settings index. Shared Jolt
        // leaves contain no collider identity, and the full ID stays in World.
        const auto *compound = static_cast<const JPH::StaticCompoundShape *>(root);
        if (!compound->IsSubShapeIDValid(id))
            return nullptr;
        JPH::SubShapeID remainder;
        const auto index = compound->GetSubShape(compound->GetSubShapeIndexFromID(id, remainder)).mUserData;
        return index < shapes.size() ? &shapes[index] : nullptr;
    }
    bool Allowed(const Shape *a, const Shape *b) const {
        return a && b && (a->Mask & (1u << b->Layer)) && (b->Mask & (1u << a->Layer));
    }
    bool SemanticDynamic(const JPH::Body &body) const {
        const auto found = Bodies.find(body.GetUserData());
        return found != Bodies.end() && found->second.Settings.Motion == MotionType::Dynamic;
    }
    JPH::ValidateResult OnContactValidate(const JPH::Body &a, const JPH::Body &b, JPH::RVec3Arg,
                                          const JPH::CollideShapeResult &hit) override {
        const Shape *first = FindShape(a, hit.mSubShapeID1), *second = FindShape(b, hit.mSubShapeID2);
        if (!Allowed(first, second))
            return JPH::ValidateResult::RejectContact;
        if (!SemanticDynamic(a) && !SemanticDynamic(b) && !first->Trigger && !second->Trigger)
            return JPH::ValidateResult::RejectContact;
        return JPH::ValidateResult::AcceptContact;
    }
    void Capture(const JPH::Body &a, const JPH::Body &b, const JPH::ContactManifold &manifold,
                 JPH::ContactSettings &settings) {
        const Shape *first = FindShape(a, manifold.mSubShapeID1),
                    *second = FindShape(b, manifold.mSubShapeID2);
        if (!first || !second)
            return;
        const auto material = CombineMaterials(first->Surface, second->Surface);
        settings.mCombinedFriction = material.Friction;
        settings.mCombinedRestitution = material.Restitution;
        settings.mIsSensor = first->Trigger || second->Trigger;
        RawEvent event;
        event.Key = {a.GetID().GetIndexAndSequenceNumber(), b.GetID().GetIndexAndSequenceNumber(),
                     manifold.mSubShapeID1.GetValue(), manifold.mSubShapeID2.GetValue()};
        auto &contact = event.Value;
        contact.FirstCollider = first->Collider;
        contact.SecondCollider = second->Collider;
        contact.Trigger = settings.mIsSensor;
        contact.Normal = Vector(manifold.mWorldSpaceNormal);
        contact.Penetration = manifold.mPenetrationDepth;
        contact.Points.reserve(manifold.mRelativeContactPointsOn1.size());
        // A witness measured relative to a very large box can lose several
        // millimetres. The sphere has an exact support point along the normal.
        if (manifold.mRelativeContactPointsOn1.size() == 1 &&
            ((first->Type == ShapeType::Sphere && second->Type == ShapeType::Box) ||
             (second->Type == ShapeType::Sphere && first->Type == ShapeType::Box))) {
            const bool onFirst = first->Type == ShapeType::Sphere;
            const auto &sphere = onFirst ? *first : *second;
            const auto &body = onFirst ? a : b;
            const auto center = body.GetPosition() + body.GetRotation() * Vector(sphere.LocalPose.Position);
            contact.Points.push_back(Position(center + manifold.mWorldSpaceNormal *
                                             (onFirst ? sphere.Radius : -sphere.Radius)));
        } else
            for (JPH::uint i = 0; i < manifold.mRelativeContactPointsOn1.size(); ++i)
                contact.Points.push_back(Position(manifold.GetWorldSpaceContactPointOn1(i)));
        if (contact.FirstCollider > contact.SecondCollider) {
            std::swap(contact.FirstCollider, contact.SecondCollider);
            contact.Normal = {-contact.Normal.X, -contact.Normal.Y, -contact.Normal.Z};
        }
        std::lock_guard<std::mutex> guard(EventMutex);
        if (Pending.size() < Pending.capacity())
            Pending.push_back(std::move(event));
        else
            Overflow = true;
    }
    void OnContactAdded(const JPH::Body &a, const JPH::Body &b, const JPH::ContactManifold &manifold,
                        JPH::ContactSettings &settings) override {
        Capture(a, b, manifold, settings);
    }
    void OnContactPersisted(const JPH::Body &a, const JPH::Body &b, const JPH::ContactManifold &manifold,
                            JPH::ContactSettings &settings) override {
        Capture(a, b, manifold, settings);
    }
    void OnContactRemoved(const JPH::SubShapeIDPair &pair) override {
        RawEvent event;
        event.Removed = true;
        event.Key = {pair.GetBody1ID().GetIndexAndSequenceNumber(),
                     pair.GetBody2ID().GetIndexAndSequenceNumber(), pair.GetSubShapeID1().GetValue(),
                     pair.GetSubShapeID2().GetValue()};
        std::lock_guard<std::mutex> guard(EventMutex);
        if (Pending.size() < Pending.capacity())
            Pending.push_back(std::move(event));
        else
            Overflow = true;
    }
    bool Dormant(const RawKey &key) const {
        // Sleeping contacts may stop producing manifolds. Keep those contacts
        // only while both original bodies are still registered and inactive.
        const auto inactive = [&](uint32_t indexAndSequence) {
            const JPH::BodyLockRead lock(Physics.GetBodyLockInterface(), JPH::BodyID(indexAndSequence));
            return lock.SucceededAndIsInBroadPhase() && !lock.GetBody().IsActive();
        };
        return inactive(key.FirstBody) && inactive(key.SecondBody);
    }
};

JoltWorld::~JoltWorld() {
    if (_Impl) {
        while (!_Impl->Bodies.empty())
            RemoveBody(_Impl->Bodies.begin()->first);
        delete _Impl;
        ReleaseJolt();
    }
}
bool JoltWorld::Initialize(std::string &error, Detail::NativeCache *meshCookCache) {
    error.clear();
    if (_Impl)
        return true;
    AcquireJolt();
    try {
        _Impl = new Impl(meshCookCache ? &static_cast<JoltMeshCache *>(meshCookCache)->Shapes : nullptr);
        return true;
    } catch (...) {
        ReleaseJolt();
        error = "Cannot initialize Jolt Physics world";
        return false;
    }
}
namespace {
// Queries and attached primitives must use the same geometry, including
// the box bevel and the zero cylindrical length of a spherical capsule.
template<class Primitive>
bool CreatePrimitive(const Primitive &shape, uint64_t collider, JPH::Shape::ShapeResult &result, std::string &error) {
    if (shape.Type == ShapeType::Box) {
        if (!Finite(shape.HalfExtents) || shape.HalfExtents.X <= 0 || shape.HalfExtents.Y <= 0 ||
            shape.HalfExtents.Z <= 0) {
            error = "Box dimensions must be positive";
            return false;
        }
        JPH::BoxShapeSettings source(Vector(shape.HalfExtents),
                                     std::min({0.05f, shape.HalfExtents.X * 0.1f,
                                               shape.HalfExtents.Y * 0.1f, shape.HalfExtents.Z * 0.1f}));
        source.mUserData = collider;
        result = source.Create();
    } else if (shape.Type == ShapeType::Sphere) {
        if (!std::isfinite(shape.Radius) || shape.Radius <= 0) {
            error = "Sphere radius must be positive";
            return false;
        }
        JPH::SphereShapeSettings source(shape.Radius);
        source.mUserData = collider;
        result = source.Create();
    } else if (shape.Type == ShapeType::Capsule) {
        if (!std::isfinite(shape.Radius) || !std::isfinite(shape.HalfHeight) || shape.Radius <= 0 ||
            shape.HalfHeight < 0) {
            error = "Capsule dimensions are invalid";
            return false;
        }
        if (shape.HalfHeight == 0) {
            JPH::SphereShapeSettings source(shape.Radius);
            source.mUserData = collider;
            result = source.Create();
        } else {
            JPH::CapsuleShapeSettings source(shape.HalfHeight, shape.Radius);
            source.mUserData = collider;
            result = source.Create();
        }
    } else {
        error = "Expected a sphere, capsule or box";
        return false;
    }
    return true;
}
} // namespace

bool JoltWorld::PutBody(const BodySettings &settings, std::string &error) {
    error.clear();
    JPH::StaticCompoundShapeSettings compound;
    for (std::size_t index = 0; index < settings.Shapes.size(); ++index) {
        const Shape &shape = settings.Shapes[index];
        JPH::Shape::ShapeResult result;
        if (shape.Type <= ShapeType::Capsule) {
            if (!CreatePrimitive(shape, shape.Collider, result, error))
                return false;
        } else {
            if (const auto *prepared = BackendAccess::Prepared(shape, PhysicsBackend::Jolt)) {
                const auto *native = static_cast<const JPH::Shape *>(prepared->Native());
                if (shape.MeshScale == Vector3{1, 1, 1})
                    compound.AddShape(Vector(shape.LocalPose.Position), Rotation(shape.LocalPose.Rotation),
                                      native, static_cast<std::uint32_t>(index));
                else {
                    const JPH::RefConst<JPH::Shape> scaled = new JPH::ScaledShape(native, Vector(shape.MeshScale));
                    compound.AddShape(Vector(shape.LocalPose.Position), Rotation(shape.LocalPose.Rotation),
                                      scaled, static_cast<std::uint32_t>(index));
                }
                continue;
            }
            result = _Impl->MeshCache.Cook(*shape.Mesh, shape.Type == ShapeType::ConvexHull, 0);
        }
        if (result.HasError()) {
            error = result.GetError().c_str();
            return false;
        }
        compound.AddShape(Vector(shape.LocalPose.Position), Rotation(shape.LocalPose.Rotation),
                          result.Get(), static_cast<std::uint32_t>(index));
    }
    JPH::Shape::ShapeResult shape;
    if (settings.Shapes.empty()) {
        JPH::EmptyShapeSettings empty;
        shape = empty.Create();
    } else
        shape = compound.Create();
    if (shape.HasError()) {
        error = shape.GetError().c_str();
        return false;
    }
    // Jolt cannot create a dynamic body with zero inverse mass and inertia.
    // A fully locked body therefore uses an immovable kinematic carrier; the
    // public settings retain their original motion type for callback semantics.
    const bool frozen = settings.AllowedDOFs == 0;
    const JPH::EMotionType motion = settings.Motion == MotionType::Static      ? JPH::EMotionType::Static
                                    : frozen                               ? JPH::EMotionType::Kinematic
                                    : settings.Motion == MotionType::Kinematic ? JPH::EMotionType::Kinematic
                                                                               : JPH::EMotionType::Dynamic;
    JPH::BodyCreationSettings description(shape.Get(), Position(settings.Transform.Position),
                                          Rotation(settings.Transform.Rotation), motion,
                                          settings.Shapes.empty()              ? 2
                                          : motion == JPH::EMotionType::Static ? 0
                                                                               : 1);
    description.mUserData = settings.Key;
    description.mLinearVelocity = frozen ? JPH::Vec3::sZero() : Vector(settings.LinearVelocity);
    description.mAngularVelocity = frozen ? JPH::Vec3::sZero() : Vector(settings.AngularVelocity);
    description.mGravityFactor = settings.GravityFactor;
    description.mLinearDamping = settings.LinearDamping;
    description.mAngularDamping = settings.AngularDamping;
    description.mMotionQuality =
        settings.Continuous ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete;
    // Keep the locked carrier available for contacts with static geometry too.
    description.mAllowSleeping = !frozen && settings.AllowSleeping;
    description.mUseManifoldReduction = false;
    description.mCollideKinematicVsNonDynamic = true;
    description.mAllowedDOFs = static_cast<JPH::EAllowedDOFs>(frozen ? 0x3fu : settings.AllowedDOFs);
    if (settings.Shapes.empty() || std::any_of(settings.Shapes.begin(),settings.Shapes.end(),[](const Shape& item){return item.Type==ShapeType::TriangleMesh;})) {
        description.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
        description.mMassPropertiesOverride.mMass = settings.Mass;
        description.mMassPropertiesOverride.mInertia =
            JPH::Mat44::sScale(JPH::Vec3::sReplicate(settings.Mass));
    } else {
        description.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        description.mMassPropertiesOverride.mMass = settings.Mass;
    }
    JPH::Body *body = _Impl->Physics.GetBodyInterface().CreateBody(description);
    if (!body) {
        error = "Jolt body capacity exceeded";
        return false;
    }
    RemoveBody(settings.Key);
    auto saved=settings;
    for (auto &item : saved.Shapes) {
        item.Mesh = nullptr;
        item.PreparedMesh = nullptr;
    }
    _Impl->Bodies.emplace(settings.Key, Impl::BodyRecord{body->GetID(), std::move(saved)});
    for (auto item : settings.Shapes) {
        if (item.Type <= ShapeType::Capsule) {
            item.Mesh = nullptr;
            item.PreparedMesh = nullptr;
            _Impl->PrimitiveShapes[item.Collider] = std::move(item);
        }
    }
    _Impl->Physics.GetBodyInterface().AddBody(body->GetID(), motion == JPH::EMotionType::Static
                                                                 ? JPH::EActivation::DontActivate
                                                                 : JPH::EActivation::Activate);
    return true;
}
void JoltWorld::RemoveBody(uint64_t key) {
    if (!_Impl)
        return;
    const auto found = _Impl->Bodies.find(key);
    if (found == _Impl->Bodies.end())
        return;
    auto &api = _Impl->Physics.GetBodyInterface();
    _Impl->KinematicTargets.erase(found->second.ID);
    api.RemoveBody(found->second.ID);
    api.DestroyBody(found->second.ID);
    for (const auto &shape : found->second.Settings.Shapes)
        if (shape.Type <= ShapeType::Capsule)
            _Impl->PrimitiveShapes.erase(shape.Collider);
    _Impl->Bodies.erase(found);
}
MeshCookStatistics JoltWorld::GetMeshCookStatistics() const {
    return _Impl?_Impl->MeshCache.GetStatistics():MeshCookStatistics{};
}
bool JoltWorld::ContainsBody(uint64_t key) const {
    return _Impl && _Impl->Bodies.count(key);
}
bool JoltWorld::GetBodyState(uint64_t key, BodyState &state) const {
    if (!_Impl)
        return false;
    const auto found = _Impl->Bodies.find(key);
    if (found == _Impl->Bodies.end())
        return false;
    auto &api = _Impl->Physics.GetBodyInterface();
    state.Transform.Position = Position(api.GetPosition(found->second.ID));
    state.Transform.Rotation = Rotation(api.GetRotation(found->second.ID));
    state.LinearVelocity = Vector(api.GetLinearVelocity(found->second.ID));
    state.AngularVelocity = Vector(api.GetAngularVelocity(found->second.ID));
    state.Active = api.IsActive(found->second.ID);
    return true;
}
bool JoltWorld::SetPose(uint64_t key, const WorldPose &value, bool kinematic, float deltaSeconds) {
    if (!_Impl || !ValidPose(value))
        return false;
    const auto found = _Impl->Bodies.find(key);
    if (found == _Impl->Bodies.end())
        return false;
    auto &api = _Impl->Physics.GetBodyInterface();
    if (kinematic && deltaSeconds > 0 && found->second.Settings.AllowedDOFs != 0) {
        if (found->second.Settings.Motion == MotionType::Kinematic)
            _Impl->KinematicTargets.insert_or_assign(found->second.ID, Detail::KinematicTarget{value, deltaSeconds});
        api.MoveKinematic(found->second.ID, Position(value.Position), Rotation(value.Rotation),
                          deltaSeconds);
    } else {
        if (_Impl->KinematicTargets.erase(found->second.ID))
            api.SetLinearAndAngularVelocity(found->second.ID, JPH::Vec3::sZero(), JPH::Vec3::sZero());
        api.SetPositionAndRotation(found->second.ID, Position(value.Position),
                                   Rotation(value.Rotation), JPH::EActivation::Activate);
    }
    return true;
}
bool JoltWorld::SetVelocity(uint64_t key, Vector3 linear, Vector3 angular) {
    if (!_Impl || !Finite(linear) || !Finite(angular))
        return false;
    const auto found = _Impl->Bodies.find(key);
    if (found == _Impl->Bodies.end() || found->second.Settings.Motion == MotionType::Static)
        return false;
    if (found->second.Settings.AllowedDOFs == 0) {
        linear = {};
        angular = {};
    }
    if (found->second.Settings.Motion == MotionType::Kinematic)
        _Impl->KinematicTargets.erase(found->second.ID);
    _Impl->Physics.GetBodyInterface().SetLinearAndAngularVelocity(found->second.ID, Vector(linear),
                                                                  Vector(angular));
    _Impl->Physics.GetBodyInterface().ActivateBody(found->second.ID);
    return true;
}
bool JoltWorld::AddForce(uint64_t key, Vector3 value, bool impulse) {
    if (!_Impl || !Finite(value))
        return false;
    const auto found = _Impl->Bodies.find(key);
    if (found == _Impl->Bodies.end() || found->second.Settings.Motion != MotionType::Dynamic)
        return false;
    if (found->second.Settings.AllowedDOFs == 0)
        return true;
    if (value.X == 0 && value.Y == 0 && value.Z == 0)
        return true;
    auto &api = _Impl->Physics.GetBodyInterface();
    if (impulse)
        api.AddImpulse(found->second.ID, Vector(value));
    else
        api.AddForce(found->second.ID, Vector(value));
    return true;
}
bool JoltWorld::AddTorque(uint64_t key, Vector3 value, bool impulse) {
    if (!_Impl || !Finite(value))
        return false;
    const auto found = _Impl->Bodies.find(key);
    if (found == _Impl->Bodies.end() || found->second.Settings.Motion != MotionType::Dynamic)
        return false;
    if (found->second.Settings.AllowedDOFs == 0)
        return true;
    if (value.X == 0 && value.Y == 0 && value.Z == 0)
        return true;
    auto &api = _Impl->Physics.GetBodyInterface();
    if (impulse)
        api.AddAngularImpulse(found->second.ID, Vector(value));
    else
        api.AddTorque(found->second.ID, Vector(value));
    return true;
}
void JoltWorld::SetGravity(Vector3 gravity) {
    if (_Impl && Finite(gravity))
        _Impl->Physics.SetGravity(Vector(gravity));
}
bool JoltWorld::Step(float delta, std::vector<Contact> &events, std::string &error) {
    error.clear();
    events.clear();
    if (!_Impl || !std::isfinite(delta) || delta <= 0) {
        error = "Invalid physics time step";
        return false;
    }
    auto &api = _Impl->Physics.GetBodyInterface();
    auto &targets = _Impl->KinematicTargets;
    for (auto it = targets.begin(); it != targets.end();) {
        auto &[id, target] = *it;
        if (target.Complete()) {
            api.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
            it = targets.erase(it);
            continue;
        }
        target.Elapsed += delta;
        // Cover the remaining distance in this step without overshooting.
        if (target.Elapsed > target.Duration)
            api.MoveKinematic(id, Position(target.Pose.Position), Rotation(target.Pose.Rotation), delta);
        ++it;
    }
    _Impl->Overflow = false;
    const auto status = _Impl->Physics.Update(delta, 1, &_Impl->Temporary, &_Impl->Jobs);
    std::set<Impl::RawKey> observed;
    for (auto &event : _Impl->Pending) {
        if (event.Removed) {
            if (!_Impl->Dormant(event.Key))
                _Impl->RawContacts.erase(event.Key);
        } else {
            _Impl->RawContacts[event.Key] = std::move(event.Value);
            observed.insert(event.Key);
        }
    }
    _Impl->Pending.clear();
    std::map<std::pair<uint64_t, uint64_t>, Contact> contacts;
    std::set<std::pair<uint64_t, uint64_t>> changed;
    for (auto it = _Impl->RawContacts.begin(); it != _Impl->RawContacts.end();) {
        if (!observed.count(it->first) && !_Impl->Dormant(it->first)) {
            it = _Impl->RawContacts.erase(it);
            continue;
        }
        const auto pair = std::make_pair(it->second.FirstCollider, it->second.SecondCollider);
        contacts[pair] = it->second;
        if (observed.count(it->first))
            changed.insert(pair);
        ++it;
    }
    for (auto &[pair, contact] : contacts) {
        const auto old = _Impl->Contacts.find(pair);
        if (old != _Impl->Contacts.end() && old->second.Trigger != contact.Trigger) {
            auto exit = old->second;
            exit.State = Contact::Phase::Exit;
            events.push_back(std::move(exit));
        }
        contact.State = old == _Impl->Contacts.end() || old->second.Trigger != contact.Trigger
                            ? Contact::Phase::Enter
                            : Contact::Phase::Stay;
        if (contact.State == Contact::Phase::Enter || changed.count(pair))
            events.push_back(contact);
    }
    for (const auto &[pair, contact] : _Impl->Contacts)
        if (!contacts.count(pair)) {
            auto exit = contact;
            exit.State = Contact::Phase::Exit;
            events.push_back(std::move(exit));
        }
    _Impl->Contacts = std::move(contacts);
    if (status != JPH::EPhysicsUpdateError::None || _Impl->Overflow) {
        error = "Jolt physics step exceeded configured contact/body capacity";
        return false;
    }
    return true;
}

bool JoltWorld::Sweep(uint64_t key, Vector3d displacement, double &safeFraction, std::string &error) const {
    safeFraction = 0;
    error.clear();
    if (!_Impl || !_Impl->Bodies.contains(key)) {
        error = "Sweep requires an existing physics body";
        return false;
    }
    const auto &source = _Impl->Bodies.at(key);
    bool solid = false;
    for (const auto &shape : source.Settings.Shapes) {
        if (shape.Trigger)
            continue;
        if (shape.Type == ShapeType::TriangleMesh) {
            error = "Sweep requires convex source shapes; triangle mesh colliders are unsupported";
            return false;
        }
        solid = true;
    }
    if (!solid) {
        error = "Sweep requires at least one non-trigger shape";
        return false;
    }
    const double length = std::hypot(displacement.X, displacement.Y, displacement.Z);
    if (!Finite(displacement) || length > std::sqrt(std::numeric_limits<float>::max())) {
        error = "Sweep displacement must be finite and representable by the shape cast";
        return false;
    }
    if (length == 0) {
        safeFraction = 1;
        return true;
    }
    const auto start = _Impl->Physics.GetBodyInterface().GetTransformedShape(source.ID);
    const JPH::Vec3 delta(static_cast<float>(displacement.X), static_cast<float>(displacement.Y),
                          static_cast<float>(displacement.Z));
    if (!start.mShape || !std::isnormal(delta.LengthSq())) {
        error = "Sweep source shape or displacement is not representable";
        return false;
    }
    // Filter both compound leaves before shortening the cast. An ignored
    // trigger or a tangential contact must not hide a later solid hit.
    struct Collector final : JPH::CastShapeCollector {
        const Impl &WorldData;
        const Impl::BodyRecord &Source;
        const JPH::Shape *Root;
        JPH::Vec3 Direction;
        const Impl::BodyRecord *Target = nullptr;
        bool Invalid = false;
        Collector(const Impl &world, const Impl::BodyRecord &source, const JPH::Shape *root, JPH::Vec3Arg direction)
            : WorldData(world), Source(source), Root(root), Direction(direction) {}
        void OnBody(const JPH::Body &body) override {
            const auto found = WorldData.Bodies.find(body.GetUserData());
            Target = found == WorldData.Bodies.end() ? nullptr : &found->second;
        }
        void AddHit(const JPH::ShapeCastResult &hit) override {
            const auto *a = Impl::FindShape(Source, Root, hit.mSubShapeID1);
            const auto *b = Target ? Impl::FindShape(*Target, GetContext()->mShape, hit.mSubShapeID2) : nullptr;
            if (!a || !b || !std::isfinite(hit.mFraction)) {
                Invalid = true;
                ForceEarlyOut();
                return;
            }
            if (a->Trigger || b->Trigger || !WorldData.Allowed(a, b))
                return;
            // The axis points from the cast shape toward the target. Rounding
            // can move a grazing contact anywhere along a parallel cast, so
            // check closing motion even when the reported fraction is positive.
            constexpr float tangentTolerance = 1.e-5f;
            if (hit.mPenetrationAxis.Dot(Direction) <= tangentTolerance * hit.mPenetrationAxis.Length())
                return;
            UpdateEarlyOutFraction(hit.mFraction);
        }
    } collector(*_Impl, source, start.mShape, delta.Normalized());
    const JPH::RShapeCast cast(start.mShape, start.GetShapeScale(), start.GetCenterOfMassTransform(), delta);
    JPH::ShapeCastSettings settings;
    settings.mReturnDeepestPoint = true;
    settings.mUseShrunkenShapeAndConvexRadius = true;
    settings.mActiveEdgeMovementDirection = delta;
    _Impl->Physics.GetNarrowPhaseQuery().CastShape(cast, settings, start.mShapePositionCOM, collector,
                                                   {}, {}, JPH::IgnoreSingleBodyFilter(source.ID));
    if (collector.Invalid) {
        error = "Sweep could not resolve a valid collider hit";
        return false;
    }
    safeFraction = std::clamp(double(collector.GetEarlyOutFraction()), 0.0, 1.0);
    return true;
}
namespace {
bool EarlierHit(const ShapeHit &a, const ShapeHit &b) {
    if (a.Fraction != b.Fraction)
        return a.Fraction < b.Fraction;
    if (a.PenetrationDepth != b.PenetrationDepth)
        return a.PenetrationDepth > b.PenetrationDepth;
    return a.Collider < b.Collider;
}

struct ShapeResults {
    const JPH::TransformedShape &Source;
    double Length;
    JPH::RVec3 Direction;
    uint32_t Mask;
    bool Triggers;
    std::span<const uint64_t> Ignored;
    std::map<uint64_t, ShapeHit> Nearest;
    bool Invalid = false;
};

// Evaluate support in world space relative to the centre of mass. Match
// mUseShrunkenShapeAndConvexRadius so rounded edges agree with the cast.
float Extent(const JPH::TransformedShape &shape, JPH::Vec3Arg axis) {
    const auto *convex = static_cast<const JPH::ConvexShape *>(shape.mShape.GetPtr());
    JPH::ConvexShape::SupportBuffer buffer;
    const auto *support = convex->GetSupportFunction(JPH::ConvexShape::ESupportMode::ExcludeConvexRadius,
                                                     buffer, shape.GetShapeScale());
    const auto local = shape.mShapeRotation.Conjugated() * axis;
    return support->GetSupport(local).Dot(local) + support->GetConvexRadius();
}

// GJK can stop just before a rounded tangent and report a closing normal.
// A separating axis perpendicular to travel stays separating for the whole
// segment. Test it against this leaf only, so a later wall is still visible.
bool Grazes(const ShapeResults &results, const JPH::TransformedShape &target, JPH::Vec3Arg normal) {
    if (target.mShape->GetType() != JPH::EShapeType::Convex)
        return false;
    // Form the lateral axis in double precision: a small longitudinal
    // component otherwise grows into a false separation over long casts.
    auto lateral = results.Direction.Cross(JPH::RVec3(normal).Cross(results.Direction));
    if (lateral.LengthSq() <= std::numeric_limits<float>::epsilon())
        return false;
    lateral = lateral.Normalized();
    const auto separation = (target.mShapePositionCOM - results.Source.mShapePositionCOM).Dot(lateral);
    const float extent = Extent(results.Source, JPH::Vec3(lateral)) + Extent(target, JPH::Vec3(-lateral));
    return separation >= extent - 4 * std::numeric_limits<float>::epsilon() * std::abs(extent);
}
} // namespace

// Keep only the best contact for each collider as triangles arrive. A target
// body can contain many different layers, triggers and shared mesh leaves.
template<class Base>
struct JoltWorld::Impl::QueryCollector final : Base {
    const Impl &Data;
    ShapeResults &Results;
    const BodyRecord *Target = nullptr;
    QueryCollector(const Impl &data, ShapeResults &results) : Data(data), Results(results) {}
    void OnBody(const JPH::Body &body) override {
        const auto found = Data.Bodies.find(body.GetUserData());
        Target = found == Data.Bodies.end() ? nullptr : &found->second;
    }
    void AddHit(const typename Base::ResultType &hit) override {
        const auto *leaf = Target ? Impl::FindShape(*Target, this->GetContext()->mShape, hit.mSubShapeID2) : nullptr;
        if (!leaf) {
            Results.Invalid = true;
            this->ForceEarlyOut();
            return;
        }
        if (!(Results.Mask & (1u << leaf->Layer)) || (!Results.Triggers && leaf->Trigger) ||
            std::find(Results.Ignored.begin(), Results.Ignored.end(), leaf->Collider) != Results.Ignored.end())
            return;

        ShapeHit value;
        value.Collider = leaf->Collider;
        JPH::SubShapeID remainder;
        const auto target = this->GetContext()->GetSubShapeTransformedShape(hit.mSubShapeID2, remainder);
        auto axis = hit.mPenetrationAxis;
        value.Position = Position(Results.Source.mShapePositionCOM + hit.mContactPointOn2);
        if constexpr (std::is_same_v<Base, JPH::CollideShapeCollector>) {
            value.PenetrationDepth = hit.mPenetrationDepth;
            // EPA has no unique minimum direction for coincident spheres.
            // Recover the exact depth and target surface with a stable axis.
            if (Results.Source.mShape->GetSubType() == JPH::EShapeSubType::Sphere &&
                target.mShape->GetSubType() == JPH::EShapeSubType::Sphere) {
                const auto delta = target.mShapePositionCOM - Results.Source.mShapePositionCOM;
                const auto distance = delta.Length();
                axis = distance > 0 ? JPH::Vec3(delta / distance) : JPH::Vec3::sAxisX();
                const auto radius = Extent(target, -axis);
                value.PenetrationDepth = double(Extent(Results.Source, axis)) + radius - distance;
                value.Position = Position(target.mShapePositionCOM - axis * radius);
            }
            if (value.PenetrationDepth <= 1.e-4)
                return;
            value.InitialOverlap = true;
        } else {
            value.Fraction = hit.mFraction;
            value.Distance = hit.mFraction * Results.Length;
        }
        // Jolt's penetration axis points from the query towards the target.
        const auto length = axis.Length();
        if (!std::isnormal(length) || !Finite(value.Position) || !std::isfinite(value.PenetrationDepth) ||
            !std::isfinite(value.Fraction) || value.Fraction < 0 || value.Fraction > 1) {
            Results.Invalid = true;
            this->ForceEarlyOut();
            return;
        }
        if (!value.InitialOverlap) {
            if (Results.Direction.Dot(JPH::RVec3(axis)) <= 1.e-5 * length || Grazes(Results, target, axis / length))
                return;
            // A touching pair can be a few nanometres apart after rotation
            // in float. Canonicalize the start in metres, not in fractions.
            if (value.Distance <= 1.e-7)
                value.Fraction = value.Distance = 0;
        }
        value.Normal = Vector(-axis / length);
        auto [it, inserted] = Results.Nearest.try_emplace(value.Collider, value);
        if (!inserted && EarlierHit(value, it->second))
            it->second = value;
    }
};

bool JoltWorld::CastShape(const QueryShape &shape, Vector3d displacement, uint32_t mask, bool triggers,
                      std::vector<ShapeHit> &hits, std::string &error,
                      std::span<const uint64_t> ignoredColliders) const {
    hits.clear();
    error.clear();
    const auto &pose = shape.Transform;
    const auto &origin = pose.Position;
    const WorldPoint end{origin.X + displacement.X, origin.Y + displacement.Y, origin.Z + displacement.Z};
    const double length = std::hypot(displacement.X, displacement.Y, displacement.Z);
    if (!_Impl || !ValidPose(pose) || !Finite(end) || !std::isfinite(length) ||
        length > std::sqrt(std::numeric_limits<float>::max())) {
        error = "CastShape requires an initialized world, valid pose and finite representable displacement";
        return false;
    }
    const JPH::Vec3 delta(static_cast<float>(displacement.X), static_cast<float>(displacement.Y),
                          static_cast<float>(displacement.Z));
    if (length && !std::isnormal(delta.LengthSq())) {
        error = "CastShape displacement is not representable";
        return false;
    }
    JPH::Shape::ShapeResult primitive;
    if (!CreatePrimitive(shape, 0, primitive, error))
        return false;
    if (primitive.HasError()) {
        error = primitive.GetError().c_str();
        return false;
    }
    if (!mask)
        return false;
    const auto base = Position(origin);
    const JPH::TransformedShape source(base, Rotation(pose.Rotation).Normalized(), primitive.Get(), JPH::BodyID());
    const auto start = source.GetCenterOfMassTransform();
    const auto scale = JPH::Vec3::sReplicate(1.f);
    const auto &query = _Impl->Physics.GetNarrowPhaseQuery();
    ShapeResults results{source, length, length ? JPH::RVec3(delta).Normalized() : JPH::RVec3::sZero(), mask, triggers,
                         ignoredColliders, {}};
    // A cast can ignore initially penetrating objects when moving out.
    // Gather penetrations separately, also handling a zero-length query.
    Impl::QueryCollector<JPH::CollideShapeCollector> overlap(*_Impl, results);
    query.CollideShape(primitive.Get(), scale, start, {}, base, overlap);
    if (length && !results.Invalid) {
        Impl::QueryCollector<JPH::CastShapeCollector> sweep(*_Impl, results);
        const JPH::RShapeCast cast(primitive.Get(), scale, start, delta);
        JPH::ShapeCastSettings settings;
        settings.mUseShrunkenShapeAndConvexRadius = true;
        settings.mActiveEdgeMovementDirection = delta;
        query.CastShape(cast, settings, base, sweep);
    }
    if (results.Invalid) {
        error = "CastShape could not resolve a valid collider contact";
        return false;
    }
    hits.reserve(results.Nearest.size());
    for (const auto &entry : results.Nearest)
        hits.push_back(entry.second);
    std::sort(hits.begin(), hits.end(), EarlierHit);
    return !hits.empty();
}

namespace {
// Restrict work to the part of the segment overlapping this body's conservative
// broad-phase bounds. Empty kilometres between bodies do not require casts.
bool ClipRayToBox(JPH::RVec3Arg origin, JPH::RVec3Arg unit, const JPH::AABox &box,
                  double &enter, double &leave) {
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double x = origin[axis], direction = unit[axis];
        if (direction == 0) {
            if (x < box.mMin[axis] || x > box.mMax[axis])
                return false;
            continue;
        }
        const double a = (box.mMin[axis] - x) / direction;
        const double b = (box.mMax[axis] - x) / direction;
        enter = std::max(enter, std::min(a, b));
        leave = std::min(leave, std::max(a, b));
        if (enter > leave)
            return false;
    }
    return true;
}

// Anchor the line at the first dominant-axis coordinate inside a candidate
// box. For a ray crossing the origin from -1e20 m the full hit distance
// cannot retain a nearby collider's offset. Keep that small offset in the
// hit position, even when two candidates have the same rounded Distance.
JPH::RVec3 AnchorOnRay(JPH::RVec3Arg start, JPH::RVec3Arg delta, unsigned axis, double coordinate) {
    if (coordinate == start[axis])
        return start;
    const double fraction = (coordinate - start[axis]) / delta[axis];
    // Recover the residual of the large multiply/add before evaluating the
    // other two coordinates on the same line.
    const double residual = coordinate - std::fma(fraction, delta[axis], start[axis]);
    auto anchor = start;
    for (unsigned i = 0; i < 3; ++i)
        anchor.SetComponent(i, i == axis ? coordinate :
            std::fma(residual, delta[i] / delta[axis], std::fma(fraction, delta[i], start[i])));
    return anchor;
}
}

bool JoltWorld::Raycast(WorldPoint origin, Vector3d displacement, uint32_t mask, bool triggers, RayHit &hit,
                    const std::vector<uint64_t>& ignoredColliders) const {
    hit = {};
    const WorldPoint end{origin.X + displacement.X, origin.Y + displacement.Y, origin.Z + displacement.Z};
    const double length = std::hypot(displacement.X, displacement.Y, displacement.Z);
    if (!_Impl || !mask || !Finite(origin) || !Finite(end) || !std::isfinite(length) || length <= 0)
        return false;
    const std::set<uint64_t> ignored(ignoredColliders.begin(),ignoredColliders.end());
    class RayShapeFilter final : public JPH::ShapeFilter {
      public:
        RayShapeFilter(const std::map<uint64_t,Shape>& shapes,const std::set<uint64_t>& ignored,uint32_t mask,bool triggers)
            : _Shapes(shapes),_Ignored(ignored),_Mask(mask),_Triggers(triggers) {}
        bool ShouldCollide(const JPH::Shape* shape,const JPH::SubShapeID&) const override {
            // Shared mesh leaves have zero userdata. Their owning BodyRecord
            // and compound index are resolved after the all-hit query.
            if(!shape->GetUserData())return true;
            const auto found=_Shapes.find(shape->GetUserData());
            // Compound/decorator roots carry no collider key. Let Jolt enter
            // those shapes, then filter each registered primitive leaf.
            if(found==_Shapes.end())return true;
            const auto& description=found->second;
            return !_Ignored.contains(description.Collider)&&(_Mask&(1u<<description.Layer))&&(_Triggers||!description.Trigger);
        }
      private:
        const std::map<uint64_t,Shape>& _Shapes;
        const std::set<uint64_t>& _Ignored;
        uint32_t _Mask;
        bool _Triggers;
    } filter(_Impl->PrimitiveShapes,ignored,mask,triggers);
    // Jolt's ordinary broad-phase ray rounds its origin to float, which can
    // miss sub-millimetre shapes at 100 km. AABox(DVec3, DVec3) rounds the
    // two ends outwards. The narrow phase still receives the original line.
    const auto start = Position(origin), finish = Position(end);
    const JPH::AABox bounds(JPH::RVec3::sMin(start, finish), JPH::RVec3::sMax(start, finish));
    JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> candidates;
    _Impl->Physics.GetBroadPhaseQuery().CollideAABox(bounds, candidates);
    const JPH::RVec3 delta(displacement.X, displacement.Y, displacement.Z);
    const JPH::RVec3 unit(displacement.X / length, displacement.Y / length, displacement.Z / length);
    const unsigned axis = JPH::Vec3(unit.Abs()).GetHighestComponentIndex();
    double nearestCoordinate = finish[axis];
    for (const auto bodyID : candidates.mHits) {
        JPH::BodyLockRead lock(_Impl->Physics.GetBodyLockInterface(), bodyID);
        if (!lock.SucceededAndIsInBroadPhase())
            continue;
        const auto &body = lock.GetBody();
        const auto &box = body.GetWorldSpaceBounds();
        const double coordinate = std::clamp(start[axis], double(box.mMin[axis]), double(box.mMax[axis]));
        double nearestLocal = !hit.Collider && coordinate == start[axis] ? length :
                              (nearestCoordinate - coordinate) / unit[axis];
        if (nearestLocal < 0)
            continue;
        const auto anchor = AnchorOnRay(start, delta, axis, coordinate);
        const double fromOrigin = (coordinate - start[axis]) / unit[axis];
        double enter = -fromOrigin, leave = nearestLocal;
        if (!ClipRayToBox(anchor, unit, box, enter, leave))
            continue;
        const auto transformed = body.GetTransformedShape();
        // Normal geometry uses 512 m segments (float ulp at most 0.061 mm).
        // A sparse body can span a much larger interval than the accuracy
        // domain of its own float geometry. Bound work even on a long miss.
        const double segmentSize = std::max(512.0, (leave - enter) / 256.0);
        // Start on the preceding cell for an exact boundary hit, so a thin
        // surface or triangle at the join is tested from its incident side.
        double offset = std::max(-fromOrigin, (std::ceil(enter / segmentSize) - 1) * segmentSize);
        while (offset <= leave && offset < nearestLocal) {
            const double span = std::min(segmentSize, nearestLocal - offset);
            const JPH::RRayCast ray(anchor + unit * offset, JPH::Vec3(unit * span));
            JPH::AllHitCollisionCollector<JPH::CastRayCollector> hits;
            transformed.CastRay(ray, JPH::RayCastSettings{}, hits, filter);
            for (const auto &result : hits.mHits) {
                const double local = offset + span * result.mFraction;
                if (result.mFraction > 1 || local > nearestLocal)
                    continue;
                const Shape *shape = _Impl->FindShape(body, result.mSubShapeID2);
                if (!shape || ignored.contains(shape->Collider) || !(mask & (1u << shape->Layer)) ||
                    (!triggers && shape->Trigger))
                    continue;
                nearestLocal = local;
                const auto position = anchor + unit * local;
                nearestCoordinate = position[axis];
                const double distance = std::clamp(fromOrigin + local, 0.0, length);
                hit.Collider = shape->Collider;
                hit.Fraction = distance / length;
                hit.Distance = distance;
                hit.Position = Position(position);
                hit.Normal = Vector(body.GetWorldSpaceSurfaceNormal(result.mSubShapeID2, position));
            }
            const double next = offset + span;
            if (next <= offset)
                break;
            offset = next;
        }
    }
    return hit.Collider != 0;
}
} // namespace GPhysics
