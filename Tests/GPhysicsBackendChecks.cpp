#include "GPhysics.h"
#include <array>
#include <future>
#include <iostream>
#include <stdexcept>

namespace {
using namespace GPhysics;
void Check(bool ok, const std::string &reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

const MeshGeometry Mesh{{{-1,0,-1},{1,0,-1},{0,0,1},{0,2,0}}, {0,2,1,0,1,3,1,2,3,2,0,3}};

void Unavailable(PhysicsBackend invalid) {
    World world;
    MeshCookCache cache;
    std::string error;
    Check(!IsBackendAvailable(invalid) && !IsBackendAvailable(invalid, error) &&
          !error.empty() && MeshArtifactFormat(invalid) == 0, "Unavailable backend advertised");
    error.clear();
    Check(!world.Initialize(error, &cache, invalid) && !error.empty(), "Silently substituted unavailable backend");
    MeshGeometry output = Mesh;
    std::vector<uint8_t> bytes{42};
    CookedMesh prepared;
    Check(!CookMeshGeometry(Mesh, true, output, error, invalid) && output.Vertices.empty() && !error.empty(),
          "Cooked geometry with unavailable backend");
    Check(!CookMeshArtifact(Mesh, true, bytes, error, invalid) && bytes == std::vector<uint8_t>{42} && !error.empty(),
          "Invalid backend corrupted output");
    Check(!prepared.Restore(bytes, true, error, invalid) && !error.empty(), "Unexpected restore");
    const auto available = IsBackendAvailable(PhysicsBackend::Jolt) ? PhysicsBackend::Jolt : PhysicsBackend::PhysX;
    Check(world.Initialize(error, &cache, available) && error.empty(), "Failure poisoned world or cache");
}

void Exercise(PhysicsBackend backend, PhysicsBackend other) {
    std::string error = "stale";
    Check(IsBackendAvailable(backend) && IsBackendAvailable(backend, error) && error.empty(),
          "Cannot initialize compiled backend: " + error);
    Check(MeshArtifactFormat(backend) && MeshArtifactFormat(backend) != MeshArtifactFormat(other),
          "Backend format identity missing or aliased");

    // No World exists while workers acquire and release the SDK.
    std::array<std::future<std::vector<uint8_t>>, 4> workers;
    for (auto &worker : workers)
        worker = std::async(std::launch::async, [backend] {
            std::vector<uint8_t> bytes;
            std::string detail;
            for (int i = 0; i < 8; ++i)
                Check(CookMeshArtifact(Mesh, true, bytes, detail, backend), detail);
            return bytes;
        });
    CookedMesh cooked;
    for (auto &worker : workers) {
        const auto bytes = worker.get();
        Check(cooked.Restore(bytes, true, error, backend), error);
        Check(!cooked.Restore(bytes, true, error, other) && !error.empty(), "Foreign artifact accepted");
        Check(cooked.SupportsScale({1,1,1}), "Failed restore destroyed prior geometry");
    }

    MeshCookCache cache;
    World first;
    Check(first.Initialize(error, &cache, backend) && first.Initialize(error, &cache, backend), error);
    BodySettings body;
    body.Key = 41;
    Shape leaf;
    leaf.Type = ShapeType::ConvexHull;
    leaf.Collider = 123;
    leaf.PreparedMesh = &cooked;
    leaf.GeometryRevision = 1;
    body.Shapes = {leaf};
    Check(first.PutBody(body, error), error);
    Check(!first.Initialize(error, &cache, other) && !error.empty() && first.ContainsBody(body.Key),
          "Live world switched backend or lost bodies");
    World second;
    Check(!second.Initialize(error, &cache, other) && !error.empty(), "Cross-backend cache accepted");
    if (IsBackendAvailable(other)) {
        Check(second.Initialize(error, nullptr, other), error);
        Check(!second.PutBody(body, error) && !error.empty() && !second.ContainsBody(body.Key),
              "Accepted foreign prepared shape");
        auto raw = body;
        raw.Shapes[0].PreparedMesh = nullptr;
        raw.Shapes[0].Mesh = &Mesh;
        Check(second.PutBody(raw, error), error);
        Check(!second.PutBody(body, error) && second.ContainsBody(body.Key), "Failed prepare lost other body");
    }
    cooked = CookedMesh{};
    RayHit hit;
    Check(first.Raycast({0,3,0}, {0,-5,0}, ~0u, true, hit) && hit.Collider == 123,
          "World retained a borrowed mesh wrapper");
}
} // namespace

int main() {
    using namespace GPhysics;
    try {
        constexpr bool jolt = GPHYSICS_TEST_HAS_JOLT;
        constexpr bool physx = GPHYSICS_TEST_HAS_PHYSX;
        {
            std::string error;
            World world;
#if defined(__APPLE__) && defined(TARGET_OS_OSX) && TARGET_OS_OSX
            static_assert(DefaultPhysicsBackend == PhysicsBackend::Jolt);
#else
            static_assert(DefaultPhysicsBackend == PhysicsBackend::PhysX);
#endif
            constexpr bool enabled = DefaultPhysicsBackend == PhysicsBackend::Jolt ? jolt : physx;
            Check(world.Initialize(error) == enabled && error.empty() == enabled &&
                  MeshArtifactFormat() == MeshArtifactFormat(DefaultPhysicsBackend),
                  "Platform default changed or silently fell back");
            MeshGeometry geometry;
            std::vector<uint8_t> bytes;
            CookedMesh prepared;
            Check(CookMeshGeometry(Mesh, true, geometry, error) == enabled && error.empty() == enabled,
                  "Default geometry backend mismatch");
            Check(CookMeshArtifact(Mesh, true, bytes, error) == enabled && error.empty() == enabled,
                  "Default artifact backend mismatch");
            Check(prepared.Restore(bytes, true, error) == enabled && error.empty() == enabled,
                  "Default restore backend mismatch");
            if (enabled) {
                Check(prepared.Restore(bytes, true, error, DefaultPhysicsBackend), error);
                Check(world.Initialize(error, nullptr, DefaultPhysicsBackend), error);
            }
        }
        Unavailable(static_cast<PhysicsBackend>(255));
        if (jolt)
            Exercise(PhysicsBackend::Jolt, PhysicsBackend::PhysX);
        else
            Unavailable(PhysicsBackend::Jolt);
        if (physx)
            Exercise(PhysicsBackend::PhysX, PhysicsBackend::Jolt);
        else
            Unavailable(PhysicsBackend::PhysX);
        std::cout << "PASS backend selection, parallel cooking, cache ownership and prepared geometry\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
