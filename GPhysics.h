#pragma once
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>
#if defined(__APPLE__)
#include <TargetConditionals.h>
#endif

// Backend-only values. No Runtime nodes, Editor/Qt, GPU objects or SDK types
// cross this boundary. The owner calls all World methods on one thread.
namespace GPhysics {
enum class PhysicsBackend : uint8_t { Jolt, PhysX };
// Build-time exclusion never changes the default. A missing backend fails
// explicitly. TARGET_OS_MAC also includes iOS, so only use TARGET_OS_OSX.
#if defined(__APPLE__) && defined(TARGET_OS_OSX) && TARGET_OS_OSX
inline constexpr PhysicsBackend DefaultPhysicsBackend = PhysicsBackend::Jolt;
#else
inline constexpr PhysicsBackend DefaultPhysicsBackend = PhysicsBackend::PhysX;
#endif
// One argument tests build support. The diagnostic overload probes actual initialization.
bool IsBackendAvailable(PhysicsBackend) noexcept;
bool IsBackendAvailable(PhysicsBackend, std::string &error);

struct Vector3 {
    float X = 0, Y = 0, Z = 0;
    bool operator==(const Vector3 &) const = default;
};
struct Quaternion {
    float X = 0, Y = 0, Z = 0, W = 1;
    bool operator==(const Quaternion &) const = default;
};
// World points and world-space displacements are in meters. Local geometry,
// velocities and directions such as normals use the float Vector3 above.
struct WorldPoint {
    double X = 0, Y = 0, Z = 0;
    bool operator==(const WorldPoint &) const = default;
};
struct Vector3d {
    double X = 0, Y = 0, Z = 0;
    bool operator==(const Vector3d &) const = default;
};
struct LocalPose {
    Vector3 Position;
    Quaternion Rotation;
    bool operator==(const LocalPose &) const = default;
};
struct WorldPose {
    WorldPoint Position;
    Quaternion Rotation;
    bool operator==(const WorldPose &) const = default;
};
enum class MotionType : uint8_t { Static, Dynamic, Kinematic };
enum class ShapeType : uint8_t { Box, Sphere, Capsule, TriangleMesh, ConvexHull };
enum class CombineMode : uint8_t { Average, Minimum, Multiply, Maximum };
struct Material {
    float Friction = 0.6f, Restitution = 0;
    CombineMode FrictionCombine = CombineMode::Average, RestitutionCombine = CombineMode::Average;
    bool operator==(const Material &) const = default;
};
// Used by the contact listener. Maximum > Multiply > Minimum > Average.
Material CombineMaterials(const Material &, const Material &);
struct MeshGeometry {
    std::vector<Vector3> Vertices;
    std::vector<uint32_t> Indices;
};
// No World or GPU is needed. Convex output is the actual cooked hull (radius 0),
// useful for editor wireframes; invalid/non-finite/degenerate input fails.
bool CookMeshGeometry(const MeshGeometry &, bool convex, MeshGeometry &, std::string &error,
                      PhysicsBackend backend = DefaultPhysicsBackend);
// Backend artifact for the selected SDK and target. Zero means unavailable.
// Cooking may run on import workers and does not need a World.
std::uint64_t MeshArtifactFormat(PhysicsBackend backend = DefaultPhysicsBackend);
bool CookMeshArtifact(const MeshGeometry &, bool convex, std::vector<std::uint8_t> &, std::string &error,
                      PhysicsBackend backend = DefaultPhysicsBackend);
// Owns immutable native geometry restored once per mesh asset and shape kind.
// The object and any borrowed views are used on the owning thread.
class CookedMesh final {
  public:
    CookedMesh() = default;
    ~CookedMesh();
    CookedMesh(const CookedMesh &) = delete;
    CookedMesh &operator=(const CookedMesh &) = delete;
    CookedMesh(CookedMesh &&) noexcept;
    CookedMesh &operator=(CookedMesh &&) noexcept;
    bool Restore(std::span<const std::uint8_t>, bool convex, std::string &error,
                 PhysicsBackend backend = DefaultPhysicsBackend);
    bool SupportsScale(Vector3) const;

  private:
    struct Impl;
    Impl *_Impl = nullptr;
    friend struct BackendAccess;
};
struct Shape {
    uint64_t Collider = 0;
    ShapeType Type = ShapeType::Box;
    GPhysics::LocalPose LocalPose;
    Vector3 HalfExtents{0.5f, 0.5f, 0.5f};
    float Radius = 0.5f, HalfHeight = 0.5f;
    // Borrowed only for PutBody; the backend never keeps or dereferences Mesh
    // after that call. GeometryRevision is an owner-issued monotonic identity.
    const MeshGeometry *Mesh = nullptr;
    // PutBody retains restored native geometry. PreparedMesh is borrowed only
    // for PutBody; MeshScale applies to that prepared leaf.
    const CookedMesh *PreparedMesh = nullptr;
    Vector3 MeshScale{1, 1, 1};
    uint64_t GeometryRevision = 0;
    bool Trigger = false;
    uint32_t Layer = 0, Mask = 0xffffffffu;
    Material Surface;
    bool operator==(const Shape &) const = default;
};
struct BodySettings {
    uint64_t Key = 0;
    MotionType Motion = MotionType::Static;
    WorldPose Transform;
    Vector3 LinearVelocity, AngularVelocity;
    float Mass = 1, GravityFactor = 1, LinearDamping = 0.05f, AngularDamping = 0.05f;
    // Translation XYZ then rotation XYZ. Zero locks all motion while preserving
    // this body's public motion type and collision/trigger participation.
    uint8_t AllowedDOFs = 0x3f;
    bool Continuous = false, AllowSleeping = true;
    std::vector<Shape> Shapes;
};
struct BodyState {
    WorldPose Transform;
    Vector3 LinearVelocity, AngularVelocity;
    bool Active = false;
};
struct Contact {
    enum class Phase : uint8_t { Enter, Stay, Exit };
    Phase State = Phase::Enter;
    uint64_t FirstCollider = 0, SecondCollider = 0;
    bool Trigger = false;
    Vector3 Normal;
    float Penetration = 0;
    std::vector<WorldPoint> Points;
};
struct RayHit {
    uint64_t Collider = 0;
    double Fraction = 0, Distance = 0;
    WorldPoint Position;
    Vector3 Normal;
};
// No body registration, geometry ownership or persistent state is required.
// Capsule HalfHeight is half the length between its cap centres, along local Y.
struct QueryShape {
    WorldPose Transform;
    ShapeType Type = ShapeType::Box;
    Vector3 HalfExtents{0.5f, 0.5f, 0.5f};
    float Radius = 0.5f, HalfHeight = 0.5f;
};
struct ShapeHit {
    uint64_t Collider = 0;
    WorldPoint Position; // Contact on the target.
    Vector3 Normal; // Target towards query shape.
    double Fraction = 0, Distance = 0, PenetrationDepth = 0;
    bool InitialOverlap = false;
};
// Backend diagnostics only; no native values or SDK virtual methods are exposed.
struct MeshCookStatistics {
    uint64_t CookCalls=0,CacheHits=0,CachedShapes=0,RetainedBytes=0;
};
// Retains only immutable cooked geometry, with exact input-content matching.
// The owner calls from one thread and keeps this alive until all borrowing
// worlds are destroyed. Body poses, contacts and collider IDs stay in World.
class MeshCookCache final {
  public:
    explicit MeshCookCache(std::size_t budget = 32u * 1024u * 1024u);
    ~MeshCookCache();
    MeshCookCache(const MeshCookCache &) = delete;
    MeshCookCache &operator=(const MeshCookCache &) = delete;

  private:
    struct Impl;
    Impl *_Impl = nullptr;
    friend class World;
};
class World {
  public:
    World();
    ~World();
    World(const World &) = delete;
    World &operator=(const World &) = delete;
    // A world and its cache bind to one backend. A different backend requires new owners.
    bool Initialize(std::string &error, MeshCookCache *meshCookCache = nullptr,
                    PhysicsBackend backend = DefaultPhysicsBackend);
    bool PutBody(const BodySettings &, std::string &error);
    void RemoveBody(uint64_t key);
    bool ContainsBody(uint64_t key) const;
    MeshCookStatistics GetMeshCookStatistics() const;
    bool GetBodyState(uint64_t key, BodyState &) const;
    // On a movable kinematic body, true and a positive duration set a finite
    // target. GetBodyState reports the arrival step's linear and angular
    // velocities. Without another command the next step holds the pose at rest.
    // A teleport cancels target motion but preserves an explicit velocity.
    bool SetPose(uint64_t key, const WorldPose &, bool kinematic, float deltaSeconds);
    // Replaces any kinematic target. Explicit kinematic velocity persists
    // until replaced, including an explicit stop with two zero vectors.
    bool SetVelocity(uint64_t key, Vector3 linear, Vector3 angular);
    bool AddForce(uint64_t key, Vector3 value, bool impulse);
    bool AddTorque(uint64_t key, Vector3 value, bool impulse);
    void SetGravity(Vector3 gravity);
    bool Step(float deltaSeconds, std::vector<Contact> &events, std::string &error);
    // Cast this body's solid convex leaves from the current pose without moving
    // it. Triangle meshes are valid targets only. Ignore self and triggers,
    // honor both leaves' collision masks. Initial tangent/separating motion is
    // allowed. Success returns the first blocking fraction in [0, 1] (1 = clear,
    // including zero displacement). The source needs at least one solid leaf.
    // Failure clears safeFraction to 0 and reports the reason in error.
    bool Sweep(uint64_t key, Vector3d displacement, double &safeFraction, std::string &error) const;
    // Translate a sphere, capsule or box at fixed rotation. A zero displacement
    // collects only penetrations deeper than 0.1 mm. During motion these are
    // always reported at fraction zero, including when moving out. Ignore
    // grazing and separating tangencies. One hit per leaf collider, sorted by
    // fraction, descending initial depth, then collider key. Explicit queries
    // use the given layer mask and trigger policy, not the collision matrix.
    // False clears hits; an empty error indicates a valid miss.
    bool CastShape(const QueryShape &, Vector3d displacement, uint32_t mask, bool triggers,
                   std::vector<ShapeHit> &hits, std::string &error,
                   std::span<const uint64_t> ignoredColliders = {}) const;
    // Ignored collider keys reject individual compound leaves, not unrelated
    // colliders on the same layer or the other leaves of a compound body.
    // Displacement describes the full finite segment. Distance is in meters
    // from origin and Fraction is relative to that segment. Misses clear hit.
    bool Raycast(WorldPoint origin, Vector3d displacement, uint32_t mask, bool triggers, RayHit &,
                 const std::vector<uint64_t>& ignoredColliders = {}) const;

  private:
    struct Impl;
    Impl *_Impl = nullptr;
};
} // namespace GPhysics
