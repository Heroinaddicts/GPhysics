#include "Simulation.h"
#include <algorithm>
#include <numeric>

namespace GPhysics::Detail {
using namespace physx;
namespace {
PxFilterFlags Filter(PxFilterObjectAttributes, PxFilterData a, PxFilterObjectAttributes, PxFilterData b,
                     PxPairFlags &pair, const void *, PxU32) {
    const auto flags = a.word2 | b.word2;
    if (!(a.word0 & b.word1) || !(a.word1 & b.word0) || !(flags & (Dynamic | Sensor)))
        return PxFilterFlag::eSUPPRESS;
    // A notification-only contact manifold provides points, normals and
    // persistence for sensors. SDK trigger pairs only report begin/end.
    pair = PxPairFlag::eDETECT_DISCRETE_CONTACT | PxPairFlag::eNOTIFY_TOUCH_FOUND |
           PxPairFlag::eNOTIFY_TOUCH_LOST | PxPairFlag::eNOTIFY_TOUCH_PERSISTS |
           PxPairFlag::eNOTIFY_CONTACT_POINTS;
    if (!(flags & Sensor))
        pair |= PxPairFlag::eSOLVE_CONTACT;
    if (flags & Continuous)
        pair |= PxPairFlag::eDETECT_CCD_CONTACT | PxPairFlag::eNOTIFY_TOUCH_CCD;
    return PxFilterFlag::eDEFAULT;
}

PxVec3d Wide(WorldPoint p) { return {p.X, p.Y, p.Z}; }
PxVec3d Wide(PxVec3 v) { return {v.x, v.y, v.z}; }
WorldPoint Absolute(PxVec3 v, Origin origin) { return {origin[0]+v.x, origin[1]+v.y, origin[2]+v.z}; }
PxTransform Local(WorldPose p, Origin origin) {
    return PxTransform(PxVec3(float(p.Position.X-origin[0]), float(p.Position.Y-origin[1]),
                              float(p.Position.Z-origin[2])), ToPx(p.Rotation));
}

struct Bounds {
    PxVec3d Min, Max;
    void Include(const Bounds &b) {
        Min = Min.minimum(b.Min);
        Max = Max.maximum(b.Max);
    }
    bool Touches(const Bounds &b) const {
        return Min.x <= b.Max.x && Min.y <= b.Max.y && Min.z <= b.Max.z &&
               b.Min.x <= Max.x && b.Min.y <= Max.y && b.Min.z <= Max.z;
    }
};

// The authoritative pose is always double. Include the swept positions and
// a conservative rotation radius before assigning nearby actors to a scene.
Bounds MotionBounds(const PxBody &body, Vector3 gravity, float dt) {
    const auto &s = body.Settings;
    const auto center = Wide(s.Transform.Position);
    const auto rotation = ToPx(s.Transform.Rotation);
    const bool rotates = s.Motion != MotionType::Static && (s.AllowedDOFs & 56) != 0;
    Bounds box{center, center};
    for (auto *shape : body.Shapes) {
        PxBounds3 bounds;
        PxGeometryQuery::computeGeomBounds(bounds, shape->getGeometry(),
                                           PxTransform(rotation) * shape->getLocalPose());
        if (rotates) {
            const PxVec3d radius(Wide(bounds.minimum.abs().maximum(bounds.maximum.abs())).magnitude());
            box.Include({center - radius, center + radius});
        } else
            box.Include({center + Wide(bounds.minimum), center + Wide(bounds.maximum)});
    }
    PxVec3d travel = Wide(ToPx(s.LinearVelocity)) * double(dt);
    if (s.Motion == MotionType::Dynamic && s.AllowedDOFs) {
        const auto acceleration = Wide(ToPx(gravity))*double(s.GravityFactor) + Wide(ToPx(body.Force))/double(s.Mass);
        travel += acceleration * (double(dt)*dt);
    }
    // Cover the SDK contact margins, including float rounding at cell edges.
    const PxVec3d margin(0.1);
    return {box.Min + travel.minimum(PxVec3d(PxZero)) - margin,
            box.Max + travel.maximum(PxVec3d(PxZero)) + margin};
}

struct Moving {
    PxBody *Body;
    Bounds Swept;
    size_t Parent;
};

size_t Root(std::vector<Moving> &list, size_t index) {
    while (list[index].Parent != index) {
        list[index].Parent = list[list[index].Parent].Parent;
        index = list[index].Parent;
    }
    return index;
}

// Connected swept bounds must use a common origin, including actors straddling
// two cells. Never join moving islands through a shared static terrain leaf.
void Group(std::vector<Moving> &list) {
    std::sort(list.begin(), list.end(), [](const Moving &a, const Moving &b) {
        if (a.Swept.Min.x != b.Swept.Min.x)
            return a.Swept.Min.x < b.Swept.Min.x;
        return a.Body->Settings.Key < b.Body->Settings.Key;
    });
    for (size_t i = 0; i < list.size(); ++i)
        list[i].Parent = i;
    for (size_t i = 0; i < list.size(); ++i) {
        const auto &box = list[i].Swept;
        for (size_t j = i+1; j < list.size() && list[j].Swept.Min.x <= box.Max.x; ++j) {
            if (!box.Touches(list[j].Swept))
                continue;
            const auto a = Root(list, i), b = Root(list, j);
            list[std::max(a,b)].Parent = std::min(a,b);
        }
    }
}

Origin Cell(WorldPoint p) {
    const auto snap = [](double x) { return 32 * std::round(x / 32); };
    return {snap(p.X), snap(p.Y), snap(p.Z)};
}
} // namespace

struct Region final : PxSimulationEventCallback {
    Origin Base;
    PxOwner<PxDefaultCpuDispatcher> Dispatcher;
    PxOwner<PxScene> Scene;
    std::map<uint64_t, PxOwner<PxRigidStatic>> Statics;
    std::map<Pair, Contact> Contacts;
    std::set<Pair> Changed;
    explicit Region(Origin base) : Base(base), Dispatcher(PxDefaultCpuDispatcherCreate(0)) {}

    void Forget(const PxBody &body) {
        for (const auto &leaf : body.Settings.Shapes) {
            std::erase_if(Contacts, [&](const auto &entry) {
                return entry.first.first == leaf.Collider || entry.first.second == leaf.Collider;
            });
        }
    }
    void onContact(const PxContactPairHeader &header, const PxContactPair *pairs, PxU32 count) override {
        if (header.flags & (PxContactPairHeaderFlag::eREMOVED_ACTOR_0 | PxContactPairHeaderFlag::eREMOVED_ACTOR_1))
            return;
        for (PxU32 index = 0; index < count; ++index) {
            const auto &pair = pairs[index];
            if (pair.flags & (PxContactPairFlag::eREMOVED_SHAPE_0 | PxContactPairFlag::eREMOVED_SHAPE_1))
                continue;
            const auto &a = *static_cast<const Shape *>(pair.shapes[0]->userData);
            const auto &b = *static_cast<const Shape *>(pair.shapes[1]->userData);
            const Pair key = std::minmax(a.Collider, b.Collider);
            if (pair.events & PxPairFlag::eNOTIFY_TOUCH_LOST)
                Contacts.erase(key);
            if (!(pair.events & (PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS |
                                 PxPairFlag::eNOTIFY_TOUCH_CCD)))
                continue;
            Contact event;
            event.FirstCollider = key.first;
            event.SecondCollider = key.second;
            event.Trigger = a.Trigger || b.Trigger;
            std::vector<PxContactPairPoint> points(pair.contactCount);
            const auto size = pair.extractContacts(points.data(), pair.contactCount);
            for (PxU32 i = 0; i < size; ++i) {
                const auto &point = points[i];
                if (i == 0 || -point.separation > event.Penetration)
                    event.Normal = FromPx(a.Collider < b.Collider ? -point.normal : point.normal);
                event.Penetration = std::max(event.Penetration, -point.separation);
                event.Points.push_back(Absolute(point.position, Base));
            }
            // For a sphere against a large box, rebuild the witness on the
            // sphere. The box's float local coordinates lose sub-mm motion.
            // CCD contacts have a different time of impact, keep their witness.
            if (size == 1 && !(pair.events & PxPairFlag::eNOTIFY_TOUCH_CCD) &&
                ((a.Type == ShapeType::Sphere && b.Type == ShapeType::Box) ||
                 (b.Type == ShapeType::Sphere && a.Type == ShapeType::Box))) {
                const int index = a.Type == ShapeType::Sphere ? 0 : 1;
                const auto &sphere = index ? b : a;
                // fetchResults exposes the end pose, but a discrete manifold
                // was generated at the beginning of the step.
                const auto &pose = *static_cast<const WorldPose *>(header.actors[index]->userData);
                const auto point = ToPx(pose.Rotation).rotate(ToPx(sphere.LocalPose.Position)) +
                                   points[0].normal * (index ? sphere.Radius : -sphere.Radius);
                event.Points.front() = {pose.Position.X + point.x, pose.Position.Y + point.y,
                                        pose.Position.Z + point.z};
            }
            Contacts[key] = std::move(event);
            Changed.insert(key);
        }
    }
    void onAdvance(const PxRigidBody *const *, const PxTransform *, PxU32) override {}
    void onWake(PxActor **, PxU32) override {}
    void onSleep(PxActor **, PxU32) override {}
    void onTrigger(PxTriggerPair *, PxU32) override {}
    void onConstraintBreak(PxConstraintInfo *, PxU32) override {}
};

Simulation::Simulation(PxPhysics &sdk) : SDK(sdk) {}
Simulation::~Simulation() = default;

Region *Simulation::EnsureRegion(Origin base, std::string &error) {
    if (auto it = Regions.find(base); it != Regions.end())
        return it->second.get();
    auto region = std::make_unique<Region>(base);
    PxSceneDesc desc(SDK.getTolerancesScale());
    desc.cpuDispatcher = region->Dispatcher.get();
    desc.filterShader = Filter;
    desc.simulationEventCallback = region.get();
    desc.flags |= PxSceneFlag::eENABLE_CCD;
    // Resolve friction at temporal substeps. The PGS strong-friction anchor
    // can pull a body back towards its previous contact after a short slide.
    // Keep static friction enabled so resting bodies still hold on slopes.
    desc.solverType = PxSolverType::eTGS;
    desc.kineKineFilteringMode = PxPairFilteringMode::eKEEP;
    desc.staticKineFilteringMode = PxPairFilteringMode::eKEEP;
    if (desc.isValid())
        region->Scene.reset(SDK.createScene(desc));
    if (!region->Scene) {
        error = "PhysX CPU scene or dispatcher creation failed";
        return nullptr;
    }
    region->Scene->userData = region.get();
    return Regions.emplace(base, std::move(region)).first->second.get();
}

void Simulation::Forget(PxBody &body) {
    if (auto *scene = body.Actor->getScene()) {
        static_cast<Region *>(scene->userData)->Forget(body);
        scene->removeActor(*body.Actor);
    }
    if (body.Settings.Motion == MotionType::Static)
        for (auto &[_, region] : Regions)
            if (region->Statics.erase(body.Settings.Key))
                region->Forget(body);
}

namespace {
struct Batch {
    Bounds Swept;
    std::vector<PxBody *> Bodies;
    std::set<uint64_t> Statics;
    Region *Target = nullptr;
};

WorldPose Advance(PxBody &body, float dt) {
    auto &s = body.Settings;
    if (auto &target = body.Target) {
        const double remaining = target->Duration - target->Elapsed;
        target->Elapsed += dt;
        if (remaining < dt) {
            const float fraction = float(remaining / dt);
            s.LinearVelocity = FromPx(ToPx(s.LinearVelocity) * fraction);
            s.AngularVelocity = FromPx(ToPx(s.AngularVelocity) * fraction);
        }
        if (target->Complete())
            return target->Pose;
    }
    WorldPose next = s.Transform;
    next.Position.X += double(s.LinearVelocity.X)*dt;
    next.Position.Y += double(s.LinearVelocity.Y)*dt;
    next.Position.Z += double(s.LinearVelocity.Z)*dt;
    const auto omega = ToPx(s.AngularVelocity);
    const float speed = omega.magnitude();
    if (speed > 0)
        next.Rotation = FromPx((PxQuat(speed*dt, omega/speed) * ToPx(next.Rotation)).getNormalized());
    return next;
}

bool PositionActor(Region &region, PxBody &body, Vector3 gravity, float dt, std::string &error) {
    auto &actor = static_cast<PxRigidDynamic &>(*body.Actor);
    auto &s = body.Settings;
    actor.userData = &body.Start;
    if (actor.getScene() != region.Scene.get()) {
        if (auto *old = actor.getScene()) {
            static_cast<Region *>(old->userData)->Forget(body);
            old->removeActor(actor);
        }
        actor.setGlobalPose(Local(s.Transform, region.Base));
        if (!region.Scene->addActor(actor)) {
            error = "PhysX cannot insert moving actor";
            return false;
        }
    }
    if (s.Motion == MotionType::Kinematic || !s.AllowedDOFs) {
        const auto next = Advance(body, dt);
        actor.setKinematicTarget(Local(next, region.Base));
        s.Transform = next;
    } else {
        if (body.Force != Vector3{})
            actor.addForce(ToPx(body.Force));
        if (body.Torque != Vector3{})
            actor.addTorque(ToPx(body.Torque));
        if (!s.AllowSleeping)
            actor.wakeUp();
        if (s.GravityFactor != 0 && s.GravityFactor != 1 && !actor.isSleeping())
            actor.addForce(ToPx(gravity) * s.GravityFactor, PxForceMode::eACCELERATION, false);
    }
    body.Force = body.Torque = {};
    return true;
}
} // namespace

bool Simulation::Step(PxWorld &world, float dt, std::vector<Contact> &events, std::string &error) {
    std::vector<Moving> moving;
    std::vector<std::pair<uint64_t, Bounds>> fixed;
    for (auto &[key, body] : world.Bodies) {
        // Keep the arrival velocity observable until the next step. A new
        // target replaces the timer and SetVelocity removes it altogether.
        if (body.Target && body.Target->Complete())
            body.CancelTarget();
        body.Start = body.Settings.Transform;
        const auto swept = MotionBounds(body, world.Gravity, dt);
        if (!swept.Min.isFinite() || !swept.Max.isFinite()) {
            error = "Invalid PhysX swept bounds";
            return false;
        }
        if (body.Settings.Motion == MotionType::Static)
            fixed.emplace_back(key, swept);
        else
            moving.push_back({&body, swept, 0});
    }
    Group(moving);
    std::map<Origin, Batch> batches;
    for (size_t i = 0; i < moving.size(); ++i) {
        const auto base = Cell(moving[Root(moving,i)].Body->Settings.Transform.Position);
        auto &batch = batches[base];
        if (batch.Bodies.empty())
            batch.Swept = moving[i].Swept;
        else
            batch.Swept.Include(moving[i].Swept);
        batch.Bodies.push_back(moving[i].Body);
    }
    for (auto &[base, batch] : batches) {
        batch.Target = EnsureRegion(base, error);
        if (!batch.Target)
            return false;
        auto &region = *batch.Target;
        region.Scene->setGravity(ToPx(world.Gravity));
        region.Changed.clear();
        for (const auto &[key, bounds] : fixed) {
            if (!bounds.Touches(batch.Swept))
                continue;
            batch.Statics.insert(key);
            if (region.Statics.contains(key))
                continue;
            auto &body = world.Bodies.at(key);
            PxOwner<PxRigidStatic> proxy(SDK.createRigidStatic(Local(body.Settings.Transform, base)));
            if (!proxy) {
                error = "PhysX cannot create static scene proxy";
                return false;
            }
            proxy->userData = &body.Start;
            for (auto *shape : body.Shapes)
                if (!proxy->attachShape(*shape)) {
                    error = "PhysX cannot attach shared static geometry";
                    return false;
                }
            if (!region.Scene->addActor(*proxy)) {
                error = "PhysX cannot insert static scene proxy";
                return false;
            }
            region.Statics.emplace(key, std::move(proxy));
        }
        std::erase_if(region.Statics, [&](const auto &entry) {
            if (batch.Statics.contains(entry.first))
                return false;
            region.Forget(world.Bodies.at(entry.first));
            return true;
        });
        for (auto *body : batch.Bodies)
            if (!PositionActor(region, *body, world.Gravity, dt, error))
                return false;
    }
    // Move all actors before simulating; no body may run in two scenes on
    // a migration frame. A persistent sleeping pair needs no callback.
    std::erase_if(Regions, [&](const auto &entry) { return !batches.contains(entry.first); });
    Active.clear();
    Changed.clear();
    for (auto &[base, batch] : batches) {
        auto &region = *batch.Target;
        PxU32 status = 0;
        if (!region.Scene->simulate(dt) || !region.Scene->fetchResults(true, &status) || status) {
            error = "PhysX CPU simulation failed";
            return false;
        }
        for (auto *body : batch.Bodies) {
            auto &s = body->Settings;
            if (s.Motion != MotionType::Dynamic || !s.AllowedDOFs)
                continue;
            const auto &actor = static_cast<PxRigidDynamic &>(*body->Actor);
            const auto pose = actor.getGlobalPose();
            if (!pose.isValid() || !actor.getLinearVelocity().isFinite() || !actor.getAngularVelocity().isFinite()) {
                error = "Invalid PhysX simulation result";
                return false;
            }
            s.Transform = {Absolute(pose.p, base), FromPx(pose.q)};
            s.LinearVelocity = FromPx(actor.getLinearVelocity());
            s.AngularVelocity = FromPx(actor.getAngularVelocity());
        }
        Active.insert(region.Contacts.begin(), region.Contacts.end());
        Changed.insert(region.Changed.begin(), region.Changed.end());
    }
    for (auto &[key, contact] : Active) {
        const auto old = Previous.find(key);
        if (old != Previous.end() && old->second.Trigger != contact.Trigger) {
            old->second.State = Contact::Phase::Exit;
            events.push_back(old->second);
        }
        if (old != Previous.end() && old->second.Trigger == contact.Trigger)
            contact.State = Contact::Phase::Stay;
        if (contact.State == Contact::Phase::Enter || Changed.contains(key))
            events.push_back(contact);
    }
    for (auto &[key, contact] : Previous)
        if (!Active.contains(key)) {
            contact.State = Contact::Phase::Exit;
            events.push_back(contact);
        }
    Previous.swap(Active);
    return true;
}
} // namespace GPhysics::Detail
