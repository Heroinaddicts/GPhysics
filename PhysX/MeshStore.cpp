#include "MeshStore.h"
#include "PxWorld.h"
#include <algorithm>
#include <array>
#include <bit>

namespace GPhysics::Detail {
namespace {
// Preserve signed zero and ignore struct padding on every target.
std::array<uint32_t, 3> VertexBits(Vector3 v) {
    return {std::bit_cast<uint32_t>(v.X), std::bit_cast<uint32_t>(v.Y), std::bit_cast<uint32_t>(v.Z)};
}
uint64_t Fingerprint(const MeshGeometry &input, bool convex) {
    uint64_t hash = 14695981039346656037ull;
    const auto mix = [&](uint64_t value) {
        hash = (hash ^ value) * 1099511628211ull;
        hash ^= hash >> 32;
    };
    mix(convex);
    mix(input.Vertices.size());
    mix(input.Indices.size());
    for (const auto v : input.Vertices)
        for (auto bits : VertexBits(v))
            mix(bits);
    for (auto index : input.Indices)
        mix(index);
    return hash;
}
bool SameGeometry(const MeshGeometry &a, const MeshGeometry &b) {
    return a.Indices == b.Indices &&
           std::equal(a.Vertices.begin(), a.Vertices.end(), b.Vertices.begin(), b.Vertices.end(),
                      [](Vector3 x, Vector3 y) { return VertexBits(x) == VertexBits(y); });
}
} // namespace

MeshStore::MeshStore(size_t budget, FingerprintFunction fingerprint)
    : _Budget(budget), _Fingerprint(fingerprint ? fingerprint : Fingerprint) {}

std::shared_ptr<const NativeMesh> MeshStore::Cook(const MeshGeometry &input, bool convex, std::string &error) {
    error.clear();
    const auto key = _Fingerprint(input, convex);
    const auto [begin, end] = _Entries.equal_range(key);
    for (auto it = begin; it != end; ++it) {
        const auto &entry = it->second;
        if (entry.Convex == convex && SameGeometry(entry.Geometry, input)) {
            ++_Statistics.CacheHits;
            return entry.Cooked;
        }
    }

    ++_Statistics.CookCalls;
    std::shared_ptr<const NativeMesh> cooked = PhysXCook(input, convex, error);
    if (!cooked)
        return {};

    // Charge the exact comparison snapshot, estimated native size, map node
    // and shared ownership. Exhaustion only disables retention of this leaf.
    const uint64_t bytes = uint64_t(input.Vertices.size()) * sizeof(Vector3) +
                           uint64_t(input.Indices.size()) * sizeof(uint32_t) + PhysXMeshBytes(*cooked) +
                           sizeof(decltype(_Entries)::value_type) + 6 * sizeof(void *);
    if (bytes <= _Budget - _Statistics.RetainedBytes) {
        _Entries.emplace(key, Entry{input, convex, cooked});
        _Statistics.RetainedBytes += bytes;
        ++_Statistics.CachedShapes;
    }
    return cooked;
}

std::unique_ptr<NativeCache> PhysXCache(size_t budget) {
    return std::make_unique<MeshStore>(budget);
}
} // namespace GPhysics::Detail
