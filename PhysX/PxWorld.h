#pragma once
#include "../Backend.h"
#include <PxPhysicsAPI.h>
#include <map>
#include <optional>
#include <tuple>

namespace GPhysics::Detail {
struct PhysXContext;
std::shared_ptr<PhysXContext> AcquirePhysX(std::string &error);
physx::PxPhysics &Physics(PhysXContext &);
std::unique_ptr<NativeMesh> PhysXCook(const MeshGeometry &, bool, std::string &);
physx::PxConvexMesh *PhysXConvexForScale(const NativeMesh &, Vector3, std::string &);
size_t PhysXMeshBytes(const NativeMesh &) noexcept;
inline physx::PxVec3 ToPx(Vector3 v) { return {v.X, v.Y, v.Z}; }
inline physx::PxQuat ToPx(Quaternion q) { return physx::PxQuat(q.X,q.Y,q.Z,q.W).getNormalized(); }
inline Vector3 FromPx(physx::PxVec3 v) { return {v.x,v.y,v.z}; }
inline Quaternion FromPx(physx::PxQuat q) { return {q.x,q.y,q.z,q.w}; }

struct ReleasePx {
    template<class T> void operator()(T *p) const { p->release(); }
};
template<class T> using PxOwner = std::unique_ptr<T, ReleasePx>;
using MaterialKey = std::tuple<float, float, CombineMode, CombineMode>;
struct AttachedShape {
    physx::PxShape *Shape;
    std::shared_ptr<physx::PxMaterial> Surface;
};
struct PxBody {
    BodySettings Settings;
    WorldPose Start;
    std::vector<AttachedShape> Shapes;
    PxOwner<physx::PxRigidActor> Actor;
    std::optional<KinematicTarget> Target;
    Vector3 Force{}, Torque{};

    void CancelTarget() {
        if (!Target)
            return;
        Target.reset();
        Settings.LinearVelocity = {};
        Settings.AngularVelocity = {};
    }
};
struct MeshStore;
struct Simulation;
struct QueryBounds {
    physx::PxVec3d Center;
    physx::PxBounds3 Box;
    const PxBody *Body;
    size_t Index;
};
struct PxWorld final : WorldBackend {
    std::shared_ptr<PhysXContext> Context;
    std::unique_ptr<MeshStore> LocalCache;
    MeshStore *Cache;
    std::unique_ptr<Simulation> Sim;
    // Outlives all body references, including during world teardown.
    std::map<MaterialKey, std::weak_ptr<physx::PxMaterial>> Materials;
    std::map<uint64_t, PxBody> Bodies;
    Vector3 Gravity{0,-9.81f,0};
    mutable std::vector<QueryBounds> Leaves;
    mutable std::vector<size_t> MovingLeaves;
    mutable bool RefreshMoving = false;
    const std::vector<QueryBounds> &QueryLeaves() const;
    void InvalidateBodies(MotionType);

    PxWorld(std::shared_ptr<PhysXContext>, NativeCache *);
    ~PxWorld() override;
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
}
