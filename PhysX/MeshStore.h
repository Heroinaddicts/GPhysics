#pragma once
#include "../Backend.h"
#include <map>

namespace GPhysics::Detail {
// Only unscaled, identity-free leaves enter the cache. Actors own shape
// instances, filters and materials. Prepared assets bypass the cache.
struct MeshStore final : NativeCache {
    using FingerprintFunction = uint64_t (*)(const MeshGeometry &, bool);
    explicit MeshStore(size_t budget = 32u * 1024u * 1024u, FingerprintFunction fingerprint = nullptr);
    std::shared_ptr<const NativeMesh> Cook(const MeshGeometry &, bool convex, std::string &error);
    MeshCookStatistics GetStatistics() const { return _Statistics; }

private:
    struct Entry {
        MeshGeometry Geometry;
        bool Convex;
        std::shared_ptr<const NativeMesh> Cooked;
    };
    std::multimap<uint64_t, Entry> _Entries;
    size_t _Budget;
    FingerprintFunction _Fingerprint;
    MeshCookStatistics _Statistics;
};
} // namespace GPhysics::Detail
