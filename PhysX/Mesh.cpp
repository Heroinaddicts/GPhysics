#include "PxWorld.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cstring>
#include <limits>
#include <string_view>

namespace GPhysics::Detail {
namespace {
using namespace physx;

// Version 2 keeps all triangle edges available to contact generation.
constexpr std::array<uint8_t, 8> Magic{'G', 'S', 'P', 'H', 'Y', 'S', 'X', 2};
constexpr size_t HeaderSize = Magic.size() + sizeof(uint64_t) + sizeof(uint32_t) + sizeof(uint64_t);
constexpr uint8_t NativeOrder = std::endian::native == std::endian::little ? 1 : 0;
constexpr uint64_t HashStart = 14695981039346656037ull;
constexpr uint64_t HashByte(uint64_t hash, uint8_t byte) {
    return (hash ^ byte) * 1099511628211ull;
}
constexpr uint64_t PayloadHash(std::span<const uint8_t> payload) {
    uint64_t hash = HashStart;
    for (const auto byte : payload)
        hash = HashByte(hash, byte);
    return hash;
}
template<class T> T Read(const uint8_t *source) {
    T value;
    std::memcpy(&value, source, sizeof(value));
    return value;
}

// Check the pinned CPU cooker's native kind and the first allocation counts
// before handing a checksummed asset to the SDK. PhysX expects trusted input.
bool ValidPayload(std::span<const uint8_t> bytes, bool convex) {
    const auto *p = bytes.data();
    if (bytes.size() < 44 || std::memcmp(p, "NXS", 3) != 0 || p[3] != NativeOrder)
        return false;
    if (convex) {
        if (std::memcmp(p + 4, "CVXM", 4) != 0 || Read<uint32_t>(p + 8) != 14 ||
            std::memcmp(p + 16, "ICE", 3) != 0 || p[19] != NativeOrder ||
            std::memcmp(p + 20, "CLHL", 4) != 0 || Read<uint32_t>(p + 24) != 9)
            return false;
        const uint64_t vertices = Read<uint32_t>(p + 28), edges = Read<uint32_t>(p + 32);
        const uint64_t polygons = Read<uint32_t>(p + 36);
        const uint64_t indices = Read<uint32_t>(p + 40);
        return vertices >= 4 && vertices <= 255 && polygons >= 4 && polygons <= 255 &&
               edges < 32768 && indices == 2 * edges && indices >= 3 * polygons && indices <= vertices * polygons &&
               44 + vertices * (sizeof(PxVec3) + 3) + polygons * sizeof(PxHullPolygon) + indices + 2 * edges <= bytes.size();
    }
    if (std::memcmp(p + 4, "MESH", 4) != 0 || Read<uint32_t>(p + 8) != 16)
        return false;
    // GuMeshData.h stores 8-bit and 16-bit index encodings in bits 2 and 3.
    const uint32_t flags = Read<uint32_t>(p + 16);
    const uint64_t stride = flags & 4 ? 1 : flags & 8 ? 2 : 4;
    const uint64_t vertices = Read<uint32_t>(p + 20), triangles = Read<uint32_t>(p + 24);
    return vertices >= 3 && triangles > 0 &&
           28 + vertices * sizeof(PxVec3) + 3 * triangles * stride <= bytes.size();
}

// Some SDK reads ignore a short byte count. Checking tell() alone could
// accept a truncated final field when the outer envelope is well formed.
class ArtifactReader final : public PxDefaultMemoryInputData {
public:
    using PxDefaultMemoryInputData::PxDefaultMemoryInputData;
    PxU64 read(void *dest, PxU64 count) override {
        const auto copied = PxDefaultMemoryInputData::read(dest, count);
        if (copied != count) {
            _Failed = true;
            std::memset(static_cast<uint8_t *>(dest) + copied, 0, static_cast<size_t>(count - copied));
        }
        return copied;
    }
    bool Complete() const { return !_Failed && tell() == getLength(); }

private:
    bool _Failed = false;
};

struct PxNativeMesh final : NativeMesh {
    // Context must outlive every mesh, even when no World exists.
    std::shared_ptr<PhysXContext> Context;
    PxOwner<PxTriangleMesh> Triangle;
    PxOwner<PxConvexMesh> Hull;
    mutable std::array<PxOwner<PxConvexMesh>, 7> Mirrors{};
    size_t PayloadBytes = 0;

    bool SupportsScale(Vector3 scale) const override {
        if (!Finite(scale))
            return false;
        const auto magnitude = ToPx(scale).abs();
        if (Hull)
            return PxMeshScale(magnitude).isValidForConvexMesh();
        // Triangle active edges and winding are baked in mesh space.
        const bool reflected = ((scale.X < 0) != (scale.Y < 0)) != (scale.Z < 0);
        const auto [low, high] = std::minmax({magnitude.x, magnitude.y, magnitude.z});
        return !reflected && high - low <= high * .0001f && PxMeshScale(ToPx(scale)).isValidForTriangleMesh();
    }

    const void *Native() const override {
        return Hull ? static_cast<const void *>(Hull.get()) : static_cast<const void *>(Triangle.get());
    }
};

bool Validate(const MeshGeometry &mesh, std::string &error) {
    const auto &points = mesh.Vertices;
    const auto &indices = mesh.Indices;
    if (points.empty() || indices.empty() || indices.size() % 3 ||
        points.size() > std::numeric_limits<uint32_t>::max() || indices.size() > std::numeric_limits<uint32_t>::max()) {
        error = "PhysX requires indexed triangles within the 32-bit mesh limits";
        return false;
    }
    for (const auto &p : points) {
        if (!Finite(p)) {
            error = "PhysX mesh contains a non-finite position";
            return false;
        }
    }
    const auto point = [&](uint32_t index) {
        const auto &p = points[index];
        return PxVec3d(p.X, p.Y, p.Z);
    };
    for (size_t i = 0; i < indices.size(); i += 3) {
        const auto a = indices[i], b = indices[i + 1], c = indices[i + 2];
        if (a >= points.size() || b >= points.size() || c >= points.size()) {
            error = "PhysX mesh index is outside the vertex buffer";
            return false;
        }
        const auto u = point(b) - point(a);
        const auto v = point(c) - point(a);
        if (u.cross(v).isZero()) {
            error = "PhysX mesh contains a degenerate triangle";
            return false;
        }
    }
    return true;
}

bool Cook(PxPhysics &physics, const MeshGeometry &mesh, bool convex,
          PxDefaultMemoryOutputStream &stream, std::string &error) {
    if (!Validate(mesh, error))
        return false;
    PxCookingParams params(physics.getTolerancesScale());
    std::vector<PxVec3> points;
    points.reserve(mesh.Vertices.size());
    if (convex) {
        // A renderer may leave unused vertices in the source buffer.
        std::vector<bool> included(mesh.Vertices.size());
        for (const auto index : mesh.Indices) {
            if (!included[index]) {
                included[index] = true;
                points.push_back(ToPx(mesh.Vertices[index]));
            }
        }
        PxConvexMeshDesc desc;
        desc.points.data = points.data();
        desc.points.stride = sizeof(PxVec3);
        desc.points.count = static_cast<PxU32>(points.size());
        desc.flags = PxConvexFlag::eCOMPUTE_CONVEX | PxConvexFlag::eSHIFT_VERTICES;
        PxConvexMeshCookingResult::Enum result = PxConvexMeshCookingResult::eFAILURE;
        if (!desc.isValid() || !PxCookConvexMesh(params, desc, stream, &result) ||
            result != PxConvexMeshCookingResult::eSUCCESS) {
            error = result == PxConvexMeshCookingResult::ePOLYGONS_LIMIT_REACHED
                        ? "PhysX convex mesh exceeds the 255 polygon limit"
                        : "PhysX could not cook a convex hull";
            return false;
        }
    } else {
        for (const auto point : mesh.Vertices)
            points.push_back(ToPx(point));
        // The SDK's active-edge angle threshold can discard a shallow ridge
        // where neither adjacent face contains the capsule's support point.
        // Losing that edge drops both simulation contacts and query MTDs.
        params.meshPreprocessParams |= PxMeshPreprocessingFlag::eDISABLE_ACTIVE_EDGES_PRECOMPUTE;
        PxTriangleMeshDesc desc;
        desc.points.data = points.data();
        desc.points.stride = sizeof(PxVec3);
        desc.points.count = static_cast<PxU32>(points.size());
        desc.triangles.data = mesh.Indices.data();
        desc.triangles.stride = 3 * sizeof(PxU32);
        desc.triangles.count = static_cast<PxU32>(mesh.Indices.size() / 3);
        if (!desc.isValid() || !PxCookTriangleMesh(params, desc, stream)) {
            error = "PhysX could not cook a triangle mesh";
            return false;
        }
    }
    if (stream.getSize() > std::numeric_limits<uint32_t>::max() ||
        !ValidPayload({stream.getData(), static_cast<size_t>(stream.getSize())}, convex)) {
        error = "Invalid or oversized PhysX cooked mesh";
        return false;
    }
    return true;
}

std::unique_ptr<PxNativeMesh> Load(const std::shared_ptr<PhysXContext> &context,
                                   std::span<const uint8_t> payload, bool convex, std::string &error) {
    auto mesh = std::make_unique<PxNativeMesh>();
    mesh->Context = context;
    mesh->PayloadBytes = payload.size();
    ArtifactReader stream(payload.data(), payload.size());
    auto &physics = Physics(*context);
    if (convex)
        mesh->Hull.reset(physics.createConvexMesh(stream));
    else
        mesh->Triangle.reset(physics.createTriangleMesh(stream));
    if (!mesh->Native() || !stream.Complete()) {
        error = "PhysX could not restore the complete native mesh";
        return {};
    }
    return mesh;
}
} // namespace

uint64_t PhysXFormat() noexcept {
    auto hash = PayloadHash(Magic);
    for (const auto part : {std::string_view(GPHYSICS_PHYSX_REVISION), std::string_view(GPHYSICS_TARGET_SYSTEM),
                            std::string_view(GPHYSICS_COMPILER_ID)})
        for (const auto byte : part)
            hash = HashByte(hash, static_cast<uint8_t>(byte));
    for (uint32_t version = PX_PHYSICS_VERSION; version; version >>= 8)
        hash = HashByte(hash, static_cast<uint8_t>(version));
    hash = HashByte(hash, PX_A64 ? 1 : PX_X64 ? 2 : PX_ARM ? 3 : PX_X86 ? 4 : 0);
    return HashByte(hash, NativeOrder);
}

bool PhysXCookArtifact(const MeshGeometry &input, bool convex, std::vector<uint8_t> &output, std::string &error) {
    error.clear();
    auto context = AcquirePhysX(error);
    if (!context)
        return false;
    PxDefaultMemoryOutputStream stream;
    if (!Cook(Physics(*context), input, convex, stream, error))
        return false;
    const auto size = static_cast<uint32_t>(stream.getSize());
    const uint64_t format = PhysXFormat(), hash = PayloadHash({stream.getData(), size});
    std::vector<uint8_t> bytes(HeaderSize + size);
    auto *p = bytes.data();
    std::memcpy(p, Magic.data(), Magic.size());
    p += Magic.size();
    std::memcpy(p, &format, sizeof(format));
    p += sizeof(format);
    std::memcpy(p, &size, sizeof(size));
    p += sizeof(size);
    std::memcpy(p, &hash, sizeof(hash));
    std::memcpy(p + sizeof(hash), stream.getData(), size);
    output.swap(bytes);
    return true;
}

std::unique_ptr<NativeMesh> PhysXRestore(std::span<const uint8_t> bytes, bool convex, std::string &error) {
    error.clear();
    if (bytes.size() < HeaderSize || !std::equal(Magic.begin(), Magic.end(), bytes.begin())) {
        error = "Expected a PhysX mesh artifact";
        return {};
    }
    const auto *p = bytes.data() + Magic.size();
    const auto payload = bytes.subspan(HeaderSize);
    if (Read<uint64_t>(p) != PhysXFormat() || Read<uint32_t>(p + sizeof(uint64_t)) != payload.size()) {
        error = "PhysX mesh format or length mismatch";
        return {};
    }
    if (!ValidPayload(payload, convex) ||
        Read<uint64_t>(p + sizeof(uint64_t) + sizeof(uint32_t)) != PayloadHash(payload)) {
        error = "PhysX mesh kind mismatch or corrupt payload";
        return {};
    }
    auto context = AcquirePhysX(error);
    if (!context)
        return {};
    return Load(context, payload, convex, error);
}

std::unique_ptr<NativeMesh> PhysXCook(const MeshGeometry &input, bool convex, std::string &error) {
    error.clear();
    auto context = AcquirePhysX(error);
    if (!context)
        return {};
    PxDefaultMemoryOutputStream stream;
    if (!Cook(Physics(*context), input, convex, stream, error))
        return {};
    return Load(context, {stream.getData(), static_cast<size_t>(stream.getSize())}, convex, error);
}

bool PhysXCookGeometry(const MeshGeometry &input, bool convex, MeshGeometry &output, std::string &error) {
    auto mesh = PhysXCook(input, convex, error);
    if (!mesh) {
        output = {};
        return false;
    }
    if (!convex) {
        output = input;
        return true;
    }
    const auto &hull = *static_cast<const PxConvexMesh *>(mesh->Native());
    MeshGeometry result;
    result.Vertices.reserve(hull.getNbVertices());
    for (PxU32 i = 0; i < hull.getNbVertices(); ++i)
        result.Vertices.push_back(FromPx(hull.getVertices()[i]));
    for (PxU32 i = 0; i < hull.getNbPolygons(); ++i) {
        PxHullPolygon face;
        if (!hull.getPolygonData(i, face) || face.mNbVerts < 3) {
            output = {};
            error = "Invalid PhysX convex hull face";
            return false;
        }
        const auto *indices = hull.getIndexBuffer() + face.mIndexBase;
        for (PxU32 j = 1; j + 1 < face.mNbVerts; ++j)
            result.Indices.insert(result.Indices.end(), {indices[0], indices[j], indices[j + 1]});
    }
    output = std::move(result);
    return true;
}

PxConvexMesh *PhysXConvexForScale(const NativeMesh &native, Vector3 scale, std::string &error) {
    error.clear();
    const auto &mesh = static_cast<const PxNativeMesh &>(native);
    if (!mesh.Hull || !mesh.SupportsScale(scale)) {
        error = "Invalid PhysX convex mesh or scale";
        return nullptr;
    }
    // A convex PxMeshScale must be positive. Bake only the signs, once per
    // combination, preserving the cooked hull's planes and exact topology.
    const unsigned mask = (scale.X < 0) | ((scale.Y < 0) << 1) | ((scale.Z < 0) << 2);
    if (!mask)
        return mesh.Hull.get();
    auto &mirror = mesh.Mirrors[mask - 1];
    if (mirror)
        return mirror.get();

    const PxVec3 signs(scale.X < 0 ? -1.f : 1.f, scale.Y < 0 ? -1.f : 1.f, scale.Z < 0 ? -1.f : 1.f);
    const bool reverse = std::popcount(mask) % 2 != 0;
    const auto &source = *mesh.Hull;
    std::vector<PxVec3> points(source.getNbVertices());
    for (PxU32 i = 0; i < source.getNbVertices(); ++i)
        points[i] = source.getVertices()[i].multiply(signs);
    std::vector<PxHullPolygon> faces(source.getNbPolygons());
    std::vector<PxU32> indices;
    for (PxU32 i = 0; i < source.getNbPolygons(); ++i) {
        auto &face = faces[i];
        if (!source.getPolygonData(i, face)) {
            error = "Invalid PhysX convex mesh face";
            return nullptr;
        }
        face.mPlane[0] *= signs.x;
        face.mPlane[1] *= signs.y;
        face.mPlane[2] *= signs.z;
        const auto *start = source.getIndexBuffer() + face.mIndexBase;
        face.mIndexBase = static_cast<PxU16>(indices.size());
        indices.insert(indices.end(), start, start + face.mNbVerts);
        if (reverse)
            std::reverse(indices.begin() + face.mIndexBase, indices.end());
    }
    PxConvexMeshDesc desc;
    desc.points.count = static_cast<PxU32>(points.size());
    desc.points.stride = sizeof(PxVec3);
    desc.points.data = points.data();
    desc.polygons.count = static_cast<PxU32>(faces.size());
    desc.polygons.stride = sizeof(PxHullPolygon);
    desc.polygons.data = faces.data();
    desc.indices.count = static_cast<PxU32>(indices.size());
    desc.indices.stride = sizeof(PxU32);
    desc.indices.data = indices.data();
    auto &physics = Physics(*mesh.Context);
    if (desc.isValid())
        mirror.reset(PxCreateConvexMesh(PxCookingParams(physics.getTolerancesScale()), desc,
                                        physics.getPhysicsInsertionCallback()));
    if (!mirror)
        error = "PhysX could not create the reflected convex mesh";
    return mirror.get();
}

size_t PhysXMeshBytes(const NativeMesh &native) noexcept {
    const auto &mesh = static_cast<const PxNativeMesh &>(native);
    // Native stream size includes the cooked acceleration structures. Each
    // lazily created mirror has the same topology as the original hull.
    size_t bytes = sizeof(mesh) + mesh.PayloadBytes;
    for (const auto &mirror : mesh.Mirrors)
        if (mirror)
            bytes += mesh.PayloadBytes;
    return bytes;
}
} // namespace GPhysics::Detail
