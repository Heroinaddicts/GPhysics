#pragma once
#include "GPhysics.h"
#include <cmath>
#include <memory>

namespace GPhysics::Detail {
template<class T> bool Finite(const T &v) {
    return std::isfinite(v.X) && std::isfinite(v.Y) && std::isfinite(v.Z);
}
template<class T> bool ValidPose(const T &pose) {
    const auto q = pose.Rotation;
    const double n = double(q.X)*q.X + double(q.Y)*q.Y + double(q.Z)*q.Z + double(q.W)*q.W;
    return Finite(pose.Position) && std::isfinite(n) && std::abs(n-1) < .001;
}
template<class T> bool ValidPrimitive(const T &s, std::string &error) {
    switch (s.Type) {
    case ShapeType::Box:
        if (Finite(s.HalfExtents) && s.HalfExtents.X > 0 && s.HalfExtents.Y > 0 && s.HalfExtents.Z > 0)
            return true;
        error = "Box dimensions must be positive";
        break;
    case ShapeType::Sphere:
    case ShapeType::Capsule:
        if (std::isfinite(s.Radius) && s.Radius > 0 &&
            (s.Type == ShapeType::Sphere || (std::isfinite(s.HalfHeight) && s.HalfHeight >= 0)))
            return true;
        error = "Invalid sphere or capsule dimensions";
        break;
    default:
        error = "Expected a sphere, capsule or box";
    }
    return false;
}

struct KinematicTarget {
    WorldPose Pose;
    float Duration;
    // Accumulate in double, then compare at the precision of the submitted
    // duration. Repeated float subtraction can leave a spurious extra step.
    double Elapsed = 0;
    bool Complete() const { return static_cast<float>(Elapsed) >= Duration; }
};

struct NativeMesh {
    virtual ~NativeMesh() = default;
    virtual bool SupportsScale(Vector3) const = 0;
    virtual const void *Native() const = 0;
};
struct NativeCache {
    virtual ~NativeCache() = default;
};

struct WorldBackend {
    virtual ~WorldBackend() = default;
    virtual bool PutBody(const BodySettings &, std::string &) = 0;
    virtual void RemoveBody(uint64_t) = 0;
    virtual bool ContainsBody(uint64_t) const = 0;
    virtual MeshCookStatistics GetMeshCookStatistics() const = 0;
    virtual bool GetBodyState(uint64_t, BodyState &) const = 0;
    virtual bool SetPose(uint64_t, const WorldPose &, bool, float) = 0;
    virtual bool SetVelocity(uint64_t, Vector3, Vector3) = 0;
    virtual bool AddForce(uint64_t, Vector3, bool) = 0;
    virtual bool AddTorque(uint64_t, Vector3, bool) = 0;
    virtual void SetGravity(Vector3) = 0;
    virtual bool Step(float, std::vector<Contact> &, std::string &) = 0;
    virtual bool Sweep(uint64_t, Vector3d, double &, std::string &) const = 0;
    virtual bool CastShape(const QueryShape &, Vector3d, uint32_t, bool, std::vector<ShapeHit> &,
                           std::string &, std::span<const uint64_t>) const = 0;
    virtual bool Raycast(WorldPoint, Vector3d, uint32_t, bool, RayHit &,
                         const std::vector<uint64_t> &) const = 0;
};

std::unique_ptr<NativeCache> JoltCache(size_t);
std::unique_ptr<WorldBackend> CreateJoltWorld(NativeCache *, std::string &);
std::uint64_t JoltFormat() noexcept;
bool JoltCookGeometry(const MeshGeometry &, bool, MeshGeometry &, std::string &);
bool JoltCookArtifact(const MeshGeometry &, bool, std::vector<uint8_t> &, std::string &);
std::unique_ptr<NativeMesh> JoltRestore(std::span<const uint8_t>, bool, std::string &);

std::unique_ptr<NativeCache> PhysXCache(size_t);
std::unique_ptr<WorldBackend> CreatePhysXWorld(NativeCache *, std::string &);
std::uint64_t PhysXFormat() noexcept;
bool PhysXCookGeometry(const MeshGeometry &, bool, MeshGeometry &, std::string &);
bool PhysXCookArtifact(const MeshGeometry &, bool, std::vector<uint8_t> &, std::string &);
std::unique_ptr<NativeMesh> PhysXRestore(std::span<const uint8_t>, bool, std::string &);
}

namespace GPhysics {
struct BackendAccess {
    static const Detail::NativeMesh *Prepared(const Shape &, PhysicsBackend);
};
}
