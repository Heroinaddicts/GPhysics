#include "Backend.h"
#include <algorithm>
#include <limits>
#include <set>
#include <utility>

namespace {
float Combine(float a, float b, GPhysics::CombineMode first, GPhysics::CombineMode second) {
    const auto mode = std::max(first, second);
    double value = 0;
    switch (mode) {
    case GPhysics::CombineMode::Average:
        value = (double(a) + b) * 0.5;
        break;
    case GPhysics::CombineMode::Minimum:
        value = std::min(a, b);
        break;
    case GPhysics::CombineMode::Multiply:
        value = double(a) * b;
        break;
    case GPhysics::CombineMode::Maximum:
        value = std::max(a, b);
        break;
    }
    return static_cast<float>(std::min(value, double(std::numeric_limits<float>::max())));
}
} // namespace

namespace GPhysics {
Material CombineMaterials(const Material &a, const Material &b) {
    Material result;
    result.FrictionCombine = std::max(a.FrictionCombine, b.FrictionCombine);
    result.RestitutionCombine = std::max(a.RestitutionCombine, b.RestitutionCombine);
    result.Friction = Combine(a.Friction, b.Friction, a.FrictionCombine, b.FrictionCombine);
    result.Restitution = Combine(a.Restitution, b.Restitution, a.RestitutionCombine, b.RestitutionCombine);
    return result;
}

struct CookedMesh::Impl {
    PhysicsBackend Kind;
    bool Convex;
    std::unique_ptr<Detail::NativeMesh> Mesh;
};

CookedMesh::~CookedMesh() { delete _Impl; }
CookedMesh::CookedMesh(CookedMesh &&other) noexcept : _Impl(std::exchange(other._Impl, nullptr)) {}
CookedMesh &CookedMesh::operator=(CookedMesh &&other) noexcept {
    if (this != &other) {
        delete _Impl;
        _Impl = std::exchange(other._Impl, nullptr);
    }
    return *this;
}

namespace {
struct Backend {
    std::unique_ptr<Detail::NativeCache> (*Cache)(size_t);
    std::unique_ptr<Detail::WorldBackend> (*Create)(Detail::NativeCache *, std::string &);
    uint64_t (*Format)() noexcept;
    bool (*Cook)(const MeshGeometry &, bool, MeshGeometry &, std::string &);
    bool (*Artifact)(const MeshGeometry &, bool, std::vector<uint8_t> &, std::string &);
    std::unique_ptr<Detail::NativeMesh> (*Restore)(std::span<const uint8_t>, bool, std::string &);
};

const Backend *Lookup(PhysicsBackend backend) noexcept {
    using namespace Detail;
    switch (backend) {
#if GPHYSICS_ENABLE_JOLT
    case PhysicsBackend::Jolt: {
        static constexpr Backend ops{JoltCache, CreateJoltWorld, JoltFormat, JoltCookGeometry,
                                     JoltCookArtifact, JoltRestore};
        return &ops;
    }
#endif
#if GPHYSICS_ENABLE_PHYSX
    case PhysicsBackend::PhysX: {
        static constexpr Backend ops{PhysXCache, CreatePhysXWorld, PhysXFormat, PhysXCookGeometry,
                                     PhysXCookArtifact, PhysXRestore};
        return &ops;
    }
#endif
    default:
        return nullptr;
    }
}

const Backend *Require(PhysicsBackend backend, std::string &error) {
    error.clear();
    const auto *ops = Lookup(backend);
    if (!ops)
        error = backend == PhysicsBackend::Jolt ? "Jolt backend was not compiled in"
              : backend == PhysicsBackend::PhysX ? "PhysX backend was not compiled in"
                                                 : "Invalid physics backend";
    return ops;
}
} // namespace

bool IsBackendAvailable(PhysicsBackend backend) noexcept { return Lookup(backend) != nullptr; }

bool IsBackendAvailable(PhysicsBackend backend, std::string &error) {
    World probe;
    return probe.Initialize(error, nullptr, backend);
}

uint64_t MeshArtifactFormat(PhysicsBackend backend) {
    const auto *ops = Lookup(backend);
    return ops ? ops->Format() : 0;
}

bool CookMeshGeometry(const MeshGeometry &mesh, bool convex, MeshGeometry &output, std::string &error,
                      PhysicsBackend backend) {
    output = {};
    const auto *ops = Require(backend, error);
    return ops && ops->Cook(mesh, convex, output, error);
}

bool CookMeshArtifact(const MeshGeometry &mesh, bool convex, std::vector<uint8_t> &bytes, std::string &error,
                      PhysicsBackend backend) {
    const auto *ops = Require(backend, error);
    return ops && ops->Artifact(mesh, convex, bytes, error);
}

bool CookedMesh::Restore(std::span<const uint8_t> bytes, bool convex, std::string &error, PhysicsBackend backend) {
    const auto *ops = Require(backend, error);
    if (!ops)
        return false;
    auto native = ops->Restore(bytes, convex, error);
    if (!native)
        return false;
    delete std::exchange(_Impl, new Impl{backend, convex, std::move(native)});
    return true;
}

bool CookedMesh::SupportsScale(Vector3 scale) const {
    return _Impl && _Impl->Mesh->SupportsScale(scale);
}

const Detail::NativeMesh *BackendAccess::Prepared(const Shape &shape, PhysicsBackend backend) {
    const auto *info = shape.PreparedMesh ? shape.PreparedMesh->_Impl : nullptr;
    if (!info || info->Kind != backend || info->Convex != (shape.Type == ShapeType::ConvexHull))
        return nullptr;
    return info->Mesh.get();
}

struct MeshCookCache::Impl {
    size_t Budget;
    PhysicsBackend Kind = DefaultPhysicsBackend;
    std::unique_ptr<Detail::NativeCache> Cache;
};

MeshCookCache::MeshCookCache(size_t budget) : _Impl(new Impl{budget, DefaultPhysicsBackend, {}}) {}
MeshCookCache::~MeshCookCache() { delete _Impl; }

struct World::Impl {
    PhysicsBackend Kind;
    MeshCookCache *Borrowed;
    std::unique_ptr<Detail::WorldBackend> World;
};

World::World() = default;
World::~World() { delete _Impl; }

bool World::Initialize(std::string &error, MeshCookCache *cache, PhysicsBackend backend) {
    const auto *ops = Require(backend, error);
    if (!ops)
        return false;
    if (_Impl) {
        if (_Impl->Kind == backend && _Impl->Borrowed == cache)
            return true;
        error = "A different physics backend or mesh cache requires a new world";
        return false;
    }
    auto *store = cache ? cache->_Impl : nullptr;
    if (store && store->Cache && store->Kind != backend) {
        error = "Physics mesh cache belongs to a different backend";
        return false;
    }
    try {
        // Commit cache ownership only when a real SDK world has been created.
        std::unique_ptr<Detail::NativeCache> pending;
        if (store && !store->Cache)
            pending = ops->Cache(store->Budget);
        auto world = ops->Create(pending ? pending.get() : store ? store->Cache.get() : nullptr, error);
        if (!world)
            return false;
        _Impl = new Impl{backend, cache, std::move(world)};
        if (pending) {
            store->Kind = backend;
            store->Cache = std::move(pending);
        }
        return true;
    } catch (...) {
        error = backend == PhysicsBackend::PhysX ? "Cannot initialize PhysX CPU world" : "Cannot initialize Jolt world";
        return false;
    }
}

bool World::PutBody(const BodySettings &settings, std::string &error) {
    using Detail::Finite;
    using Detail::ValidPose;
    error.clear();
    if (!_Impl || !settings.Key || !ValidPose(settings.Transform) || !std::isfinite(settings.Mass) ||
        settings.Mass <= 0 || !Finite(settings.LinearVelocity) || !Finite(settings.AngularVelocity) ||
        (settings.AllowedDOFs & ~0x3fu) || settings.Motion > MotionType::Kinematic ||
        !std::isfinite(settings.GravityFactor) || !std::isfinite(settings.LinearDamping) ||
        settings.LinearDamping < 0 || !std::isfinite(settings.AngularDamping) ||
        settings.AngularDamping < 0) {
        error = "Invalid physics body settings";
        return false;
    }
    std::set<uint64_t> keys;
    for (std::size_t index = 0; index < settings.Shapes.size(); ++index) {
        const Shape &shape = settings.Shapes[index];
        if (!shape.Collider || !keys.insert(shape.Collider).second || !ValidPose(shape.LocalPose) ||
            shape.Layer > 31 || !std::isfinite(shape.Surface.Friction) || shape.Surface.Friction < 0 ||
            !std::isfinite(shape.Surface.Restitution) || shape.Surface.Restitution < 0 ||
            shape.Surface.Restitution > 1 || shape.Type > ShapeType::ConvexHull ||
            shape.Surface.FrictionCombine > CombineMode::Maximum ||
            shape.Surface.RestitutionCombine > CombineMode::Maximum) {
            error = "Invalid physics collider settings";
            return false;
        }
        if (shape.Type <= ShapeType::Capsule) {
            if (!Detail::ValidPrimitive(shape, error))
                return false;
        } else {
            if ((!shape.Mesh && !shape.PreparedMesh) || !shape.GeometryRevision) {
                error = "MeshCollider geometry is unavailable";
                return false;
            }
            if (shape.Type==ShapeType::TriangleMesh && (settings.Motion==MotionType::Dynamic || shape.Trigger)) {
                error="Non-convex MeshCollider requires a static/kinematic non-trigger body";return false;
            }
            if (shape.PreparedMesh && (!BackendAccess::Prepared(shape, _Impl->Kind) ||
                                       !shape.PreparedMesh->SupportsScale(shape.MeshScale))) {
                error = "Prepared MeshCollider does not match backend, shape or scale";
                return false;
            }
        }
    }
    return _Impl->World->PutBody(settings, error);
}

void World::RemoveBody(uint64_t key) {
    if (_Impl)
        _Impl->World->RemoveBody(key);
}
bool World::ContainsBody(uint64_t key) const { return _Impl && _Impl->World->ContainsBody(key); }
MeshCookStatistics World::GetMeshCookStatistics() const {
    return _Impl ? _Impl->World->GetMeshCookStatistics() : MeshCookStatistics{};
}
bool World::GetBodyState(uint64_t key, BodyState &state) const {
    return _Impl && _Impl->World->GetBodyState(key, state);
}
bool World::SetPose(uint64_t key, const WorldPose &pose, bool kinematic, float delta) {
    return _Impl && Detail::ValidPose(pose) && std::isfinite(delta) &&
           _Impl->World->SetPose(key, pose, kinematic, delta);
}
bool World::SetVelocity(uint64_t key, Vector3 linear, Vector3 angular) {
    return _Impl && Detail::Finite(linear) && Detail::Finite(angular) &&
           _Impl->World->SetVelocity(key, linear, angular);
}
bool World::AddForce(uint64_t key, Vector3 value, bool impulse) {
    return _Impl && Detail::Finite(value) && _Impl->World->AddForce(key, value, impulse);
}
bool World::AddTorque(uint64_t key, Vector3 value, bool impulse) {
    return _Impl && Detail::Finite(value) && _Impl->World->AddTorque(key, value, impulse);
}
void World::SetGravity(Vector3 gravity) {
    if (_Impl && Detail::Finite(gravity))
        _Impl->World->SetGravity(gravity);
}
bool World::Step(float delta, std::vector<Contact> &events, std::string &error) {
    events.clear();
    error.clear();
    if (!_Impl || !std::isfinite(delta) || delta <= 0) {
        error = "Invalid physics time step";
        return false;
    }
    return _Impl->World->Step(delta, events, error);
}
bool World::Sweep(uint64_t key, Vector3d displacement, double &fraction, std::string &error) const {
    fraction = 0;
    if (!_Impl) {
        error = "Physics world is not initialized";
        return false;
    }
    return _Impl->World->Sweep(key, displacement, fraction, error);
}
bool World::CastShape(const QueryShape &shape, Vector3d displacement, uint32_t mask, bool triggers,
                      std::vector<ShapeHit> &hits, std::string &error, std::span<const uint64_t> ignored) const {
    hits.clear();
    if (!_Impl) {
        error = "Physics world is not initialized";
        return false;
    }
    return _Impl->World->CastShape(shape, displacement, mask, triggers, hits, error, ignored);
}
bool World::Raycast(WorldPoint origin, Vector3d displacement, uint32_t mask, bool triggers, RayHit &hit,
                    const std::vector<uint64_t> &ignored) const {
    hit = {};
    return _Impl && _Impl->World->Raycast(origin, displacement, mask, triggers, hit, ignored);
}
} // namespace GPhysics
