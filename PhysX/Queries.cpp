#include "PxWorld.h"
#include <extensions/PxGjkQueryExt.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace GPhysics::Detail {
namespace {
using namespace physx;

PxVec3d Wide(PxVec3 v) { return {v.x, v.y, v.z}; }
PxVec3 Narrow(PxVec3d v) { return {float(v.x), float(v.y), float(v.z)}; }
PxVec3d Wide(WorldPoint p) { return {p.X, p.Y, p.Z}; }
WorldPoint Point(PxVec3d p) { return {p.x, p.y, p.z}; }

// A shape borrows either an attached PxShape's geometry or a stack primitive.
// Keep its world translation outside the float transform used by the SDK.
struct Leaf {
    const PxGeometry &Geometry;
    PxVec3d Center;
    PxTransform Pose;
    PxBounds3 Bounds;

    Leaf(const PxGeometry &geometry, PxVec3d center, PxQuat rotation)
        : Geometry(geometry), Center(center), Pose(rotation.getNormalized()) {
        PxGeometryQuery::computeGeomBounds(Bounds, Geometry, Pose);
    }
};

Leaf Attached(const PxBody &body, size_t index) {
    const auto &pose = body.Settings.Transform;
    const auto &shape = *body.Shapes[index].Shape;
    const auto local = shape.getLocalPose();
    const auto q = ToPx(pose.Rotation);
    const auto offset = PxQuatd(q.x, q.y, q.z, q.w).getNormalized().rotate(Wide(local.p));
    return {shape.getGeometry(), Wide(pose.Position) + offset, q * local.q};
}

struct Filter {
    uint32_t Mask;
    bool Triggers;
    std::span<const uint64_t> Ignored;
    bool Accept(const Shape &shape) const {
        return (Mask & (1u << shape.Layer)) && (Triggers || !shape.Trigger) &&
               std::find(Ignored.begin(), Ignored.end(), shape.Collider) == Ignored.end();
    }
};

struct Segment {
    PxVec3d Delta, Unit;
    double Length;
    unsigned Axis;

    explicit Segment(Vector3d delta) : Delta(delta.X, delta.Y, delta.Z), Unit(PxZero),
        Length(std::hypot(delta.X, delta.Y, delta.Z)), Axis(0) {
        if (Length > 0 && std::isfinite(Length)) {
            Unit = {Delta.x / Length, Delta.y / Length, Delta.z / Length};
            if (std::abs(Unit.y) > std::abs(Unit.x))
                Axis = 1;
            if (std::abs(Unit.z) > std::abs(Unit[Axis]))
                Axis = 2;
        }
    }
    bool ValidCast() const {
        // Some three-argument hypot implementations return zero for (0, NaN, 0).
        return Delta.isFinite() && (Length == 0 ||
               (Length <= std::sqrt(std::numeric_limits<float>::max()) &&
                std::isnormal(Narrow(Delta).magnitudeSquared())));
    }
};

constexpr double ClipPadding = .01;

// Keep the broad test in the leaf's translated frame, exactly like Clip.
// Adding the extents to a very large world coordinate can lose a thin leaf.
struct QueryRange {
    PxVec3d Min, Max, SourceMin, SourceMax;

    QueryRange(PxVec3d origin, const Segment &line, const Leaf *source = nullptr)
        : Min(origin.minimum(origin + line.Delta)), Max(origin.maximum(origin + line.Delta)),
          SourceMin(source ? Wide(source->Bounds.minimum) : PxVec3d(PxZero)),
          SourceMax(source ? Wide(source->Bounds.maximum) : PxVec3d(PxZero)) {}

    bool Touches(const QueryBounds &target) const {
        for (unsigned i = 0; i < 3; ++i)
            if (Max[i] - target.Center[i] < target.Box.minimum[i] - SourceMax[i] - ClipPadding ||
                Min[i] - target.Center[i] > target.Box.maximum[i] - SourceMin[i] + ClipPadding)
                return false;
        return true;
    }
};

// Clip the line against a single leaf's expanded bounds, never the compound
// root. Even if a start at 1e20 m rounds both faces to the same distance,
// the local endpoints retain the face coordinates and the gap between them.
struct Interval {
    PxVec3d Start;
    double Offset;
    float Length;

    bool Clip(PxVec3d origin, const Segment &line, const Leaf &target, const Leaf *source = nullptr) {
        auto low = Wide(target.Bounds.minimum), high = Wide(target.Bounds.maximum);
        if (source) {
            low -= Wide(source->Bounds.maximum);
            high -= Wide(source->Bounds.minimum);
        }
        // Leave a small run-up to avoid starting on the contact boundary.
        const PxVec3d pad(ClipPadding);
        low -= pad;
        high += pad;
        const unsigned axis = line.Axis;
        auto anchor = origin - target.Center;
        const auto end = origin + line.Delta - target.Center;
        double enter = 0, leave = 0, initial = 0;
        if (line.Length > 0) {
            const double coordinate = target.Center[axis];
            const double fraction = (coordinate - origin[axis]) / line.Delta[axis];
            const double residual = coordinate - std::fma(fraction, line.Delta[axis], origin[axis]);
            for (unsigned i = 0; i < 3; ++i) {
                anchor[i] = i == axis ? 0 :
                    std::fma(residual, line.Delta[i] / line.Delta[axis],
                             std::fma(fraction, line.Delta[i], origin[i])) - target.Center[i];
            }
            initial = enter = (origin[axis] - coordinate) / line.Unit[axis];
            leave = end[axis] / line.Unit[axis];
        }
        for (unsigned i = 0; i < 3; ++i) {
            if (line.Unit[i] == 0) {
                if (anchor[i] < low[i] || anchor[i] > high[i])
                    return false;
                continue;
            }
            auto a = (low[i] - anchor[i]) / line.Unit[i];
            auto b = (high[i] - anchor[i]) / line.Unit[i];
            enter = std::max(enter, std::min(a, b));
            leave = std::min(leave, std::max(a, b));
            if (leave < enter)
                return false;
        }
        Offset = enter - initial;
        Start = Offset == 0 ? origin - target.Center : anchor + line.Unit * enter;
        Length = std::nextafter(float(leave - enter), std::numeric_limits<float>::infinity());
        return Start.isFinite() && std::isfinite(Length);
    }
};

double Support(const Leaf &shape, PxVec3d axis) {
    const auto local = shape.Pose.q.rotateInv(Narrow(axis));
    switch (shape.Geometry.getType()) {
    case PxGeometryType::eSPHERE:
        return static_cast<const PxSphereGeometry &>(shape.Geometry).radius;
    case PxGeometryType::eCAPSULE: {
        const auto &capsule = static_cast<const PxCapsuleGeometry &>(shape.Geometry);
        return capsule.radius + capsule.halfHeight * std::abs(local.x);
    }
    case PxGeometryType::eBOX:
        return static_cast<const PxBoxGeometry &>(shape.Geometry).halfExtents.dot(local.abs());
    case PxGeometryType::eCONVEXMESH: {
        const auto &hull = static_cast<const PxConvexMeshGeometry &>(shape.Geometry);
        const auto *points = hull.convexMesh->getVertices();
        float limit = -std::numeric_limits<float>::infinity();
        for (PxU32 i = 0; i < hull.convexMesh->getNbVertices(); ++i)
            limit = std::max(limit, hull.scale.transform(points[i]).dot(local));
        return limit;
    }
    default:
        return std::numeric_limits<double>::infinity();
    }
}

// A supporting plane parallel to travel separates the two shapes for the
// entire sweep. Check the projected normal as well as the centre vector:
// at a box edge a precise sweep can return the entering face's normal.
bool Grazes(const Leaf &source, const Leaf &target, PxVec3d delta, PxVec3d unit, PxVec3 normal) {
    if (target.Geometry.getType() == PxGeometryType::eTRIANGLEMESH)
        return false;
    for (const auto &v : {Wide(normal), delta}) {
        auto lateral = unit.cross(v.cross(unit));
        if (lateral.magnitudeSquared() < 1.e-12)
            continue;
        lateral = lateral.getNormalized();
        if (delta.dot(lateral) < 0)
            lateral = -lateral;
        const double reach = Support(source, -lateral) + Support(target, lateral);
        if (delta.dot(lateral) >= reach - std::abs(reach) * 4 * std::numeric_limits<float>::epsilon())
            return true;
    }
    return false;
}

// The rounded cap's projection onto a box face gives the exact normal at
// rest, including a zero-depth contact where the SDK may report no MTD.
// A distance test on large off-centre floors can otherwise rotate that normal
// towards an edge. Keep the SDK's segment/edge solution outside the face.
bool CapOnFace(const Leaf &source, const Leaf &target, PxVec3 center, PxVec3 &normal, float &depth) {
    if (target.Geometry.getType() != PxGeometryType::eBOX)
        return false;
    float radius;
    PxVec3 half(PxZero);
    if (source.Geometry.getType() == PxGeometryType::eCAPSULE) {
        const auto &capsule = static_cast<const PxCapsuleGeometry &>(source.Geometry);
        radius = capsule.radius;
        half = target.Pose.q.rotateInv(source.Pose.q.getBasisVector0()) * capsule.halfHeight;
    } else if (source.Geometry.getType() == PxGeometryType::eSPHERE)
        radius = static_cast<const PxSphereGeometry &>(source.Geometry).radius;
    else
        return false;
    const auto extents = static_cast<const PxBoxGeometry &>(target.Geometry).halfExtents;
    const auto local = target.Pose.q.rotateInv(center);
    for (unsigned axis = 0; axis < 3; ++axis) {
        const float sign = local[axis] < 0 ? -1.f : 1.f;
        const auto cap = local - half * (sign * half[axis] < 0 ? -1.f : 1.f);
        const float gap = sign * cap[axis] - extents[axis];
        const unsigned a = (axis + 1) % 3, b = (axis + 2) % 3;
        if (gap >= 0 && gap <= radius + 1.e-6f && std::abs(cap[a]) <= extents[a] &&
            std::abs(cap[b]) <= extents[b]) {
            PxVec3 face(PxZero);
            face[axis] = sign;
            normal = target.Pose.q.rotate(face).getNormalized();
            depth = std::max(0.f, radius - gap);
            return true;
        }
    }
    return false;
}

const auto SweepFlags = PxHitFlag::eDEFAULT | PxHitFlag::ePRECISE_SWEEP;
constexpr float OverlapTolerance = 1.e-4f;

// A sweep starting on a mesh reports -direction instead of a surface normal.
// For convex hulls PhysX can also stop short by its GJK tolerance. Project
// onto the actual cooked triangle plane to recover the first possible TOI.
bool ResolveTriangle(const Leaf &source, const Leaf &target, const Interval &interval,
                     PxVec3d unit, PxGeomSweepHit &hit) {
    if (target.Geometry.getType() != PxGeometryType::eTRIANGLEMESH ||
        (!hit.hadInitialOverlap() && source.Geometry.getType() != PxGeometryType::eCONVEXMESH))
        return true;
    const auto &mesh = static_cast<const PxTriangleMeshGeometry &>(target.Geometry);
    if (hit.faceIndex >= mesh.triangleMesh->getNbTriangles())
        return true;
    PxTriangle face;
    PxMeshQuery::getTriangle(mesh, target.Pose, hit.faceIndex, face);
    PxVec3 normal;
    face.normal(normal);
    const auto v = interval.Start - Wide(face.verts[0]);
    // Overlap sweeps can report an initial overlap from the back even though
    // the one-sided mesh did not generate a contact there.
    if (hit.hadInitialOverlap() && v.dot(Wide(normal)) < -1.e-6)
        return false;
    const double gap = v.dot(Wide(normal)) - Support(source, -Wide(normal));
    // For a touching face PhysX reports -direction, even when the motion is
    // almost tangent. Use the same tolerance as the initial overlap test:
    // small penetration and rounding must not turn a floor into a wall.
    if (hit.hadInitialOverlap() && std::abs(gap) <= OverlapTolerance)
        hit.normal = normal;
    const double speed = -unit.dot(Wide(normal));
    if (speed > 1.e-5 && gap > 0)
        hit.distance = std::max(hit.distance, float(gap / speed));
    return true;
}

// The edge witness from a box sweep may fall slightly beyond the target.
// Constrain that point to the actual surface, including cooked triangles.
WorldPoint OnTarget(const Leaf &target, PxVec3 candidate) {
    PxVec3 nearest;
    if (PxGeometryQuery::pointDistance(candidate, target.Geometry, target.Pose, &nearest) > 0)
        candidate = nearest;
    return Point(target.Center + Wide(candidate));
}

// Recover a point on the target, not the penetrating surface of the source.
// The MTD separates the pair. Sweep back from slightly beyond that position
// to resolve a unique witness even for coincident centres or flat faces.
bool ContactPoint(const Leaf &source, const Leaf &target, PxTransform start, PxVec3 normal,
                  float depth, WorldPoint &point) {
    if (target.Geometry.getType() == PxGeometryType::eSPHERE) {
        const auto radius = static_cast<const PxSphereGeometry &>(target.Geometry).radius;
        point = Point(target.Center + Wide(normal) * double(radius));
        return true;
    }
    // For near-coincident capsule axes the SDK may return an arbitrary MTD
    // axis. Start beyond the supporting plane if that MTD still overlaps.
    double retreat = depth;
    if (target.Geometry.getType() != PxGeometryType::eTRIANGLEMESH)
        retreat = std::max(retreat, Support(source, -Wide(normal)) + Support(target, Wide(normal)) -
                                    Wide(start.p).dot(Wide(normal)));
    start.p += normal * (float(retreat) + .01f);
    PxGeomSweepHit witness;
    if (PxGeometryQuery::sweep(-normal, float(retreat) + .02f, source.Geometry, start, target.Geometry, target.Pose,
                               witness, SweepFlags) && (witness.flags & PxHitFlag::ePOSITION)) {
        point = OnTarget(target, witness.position);
    } else {
        // Multiple triangle contacts can yield an aggregate MTD that leaves
        // the source straddling an edge. Casts starting inside have no witness.
        PxVec3 nearest;
        if (!(PxGeometryQuery::pointDistance(start.p, target.Geometry, target.Pose, &nearest) > 0))
            return false;
        point = Point(target.Center + Wide(nearest));
    }
    return Finite(point);
}

// With all cooked edges active the SDK mesh MTD can add the corrections
// from several coplanar triangles. A capsule spanning an internal edge then
// acquires a fictitious sideways normal. Find a single closest pair between
// the cap-centre segment and the actual surface, in the target's local frame.
struct CapsuleContact {
    PxVec3d A, B;
    double Radius, Depth = -std::numeric_limits<double>::infinity();
    PxVec3d Normal{PxZero}, Point{PxZero};

    void Candidate(PxVec3d axisPoint, PxVec3d trianglePoint, PxVec3d faceNormal) {
        const auto offset = axisPoint - trianglePoint;
        const double distance = offset.magnitude();
        if (distance > Radius + 1.e-7 || offset.dot(faceNormal) < -1.e-8)
            return;
        const bool crossing = distance < 1.e-9;
        const double depth = crossing ? Radius - std::min((A-trianglePoint).dot(faceNormal),
                                                           (B-trianglePoint).dot(faceNormal))
                                      : Radius - distance;
        if (depth > Depth) {
            Depth = depth;
            Normal = crossing ? faceNormal : offset / distance;
            Point = trianglePoint;
        }
    }

    void Triangle(const PxTriangle &triangle) {
        const auto a = Wide(triangle.verts[0]), b = Wide(triangle.verts[1]), c = Wide(triangle.verts[2]);
        const auto normal = (b-a).cross(c-a).getNormalized();
        const auto ab = B-A;
        const double da = (A-a).dot(normal), db = (B-a).dot(normal);
        if (std::min(da,db) > Radius + 1.e-7 || std::max(da,db) < 0)
            return;
        // A face minimum occurs at a segment endpoint or where it crosses
        // the plane. A parallel segment may instead enter through an edge.
        const auto onFace = [&](PxVec3d p, double d) {
            const auto q = p - normal*d;
            if ((b-a).cross(q-a).dot(normal) >= 0 && (c-b).cross(q-b).dot(normal) >= 0 &&
                (a-c).cross(q-c).dot(normal) >= 0)
                Candidate(p, q, normal);
        };
        onFace(A,da);
        onFace(B,db);
        if (da*db < 0)
            onFace(A + ab*(da/(da-db)),0);
        const auto onEdge = [&](PxVec3d u, PxVec3d v) {
            const auto edge = v-u, base = A-u;
            const double l = ab.dot(ab), m = edge.dot(edge), k = ab.dot(edge);
            const double p = ab.dot(base), q = edge.dot(base);
            const double det = l*m-k*k;
            if (m == 0)
                return;
            double s = det > l*m*1.e-14 ? std::clamp((k*q-m*p)/det,0.,1.) : 0.;
            const double t = std::clamp((q+k*s)/m,0.,1.);
            if (l != 0)
                s = std::clamp((k*t-p)/l,0.,1.);
            Candidate(A + ab*s, u + edge*t, normal);
        };
        onEdge(a,b);
        onEdge(b,c);
        onEdge(c,a);
    }
};

bool MeshContact(const Leaf &source, const Leaf &target, PxVec3d center, PxVec3 &normal,
                 float &depth, WorldPoint &point) {
    const auto &mesh = static_cast<const PxTriangleMeshGeometry &>(target.Geometry);
    PxVec3d half(PxZero);
    double radius;
    if (source.Geometry.getType() == PxGeometryType::eSPHERE)
        radius = static_cast<const PxSphereGeometry &>(source.Geometry).radius;
    else {
        const auto &capsule = static_cast<const PxCapsuleGeometry &>(source.Geometry);
        radius = capsule.radius;
        half = Wide(source.Pose.q.getBasisVector0()).getNormalized() * double(capsule.halfHeight);
    }
    CapsuleContact contact{center-half, center+half, radius};
    const PxBoxGeometry bounds(source.Bounds.getExtents() + PxVec3(.001f));
    const PxTransform box(Narrow(center));
    bool overflow = false;
    PxU32 offset = 0;
    do {
        PxU32 indices[128];
        const auto count = PxMeshQuery::findOverlapTriangleMesh(bounds, box, mesh, target.Pose,
                                                                indices, 128, offset, overflow);
        if (!count)
            break;
        offset += count;
        for (PxU32 i=0; i<count; ++i) {
            PxTriangle triangle;
            PxMeshQuery::getTriangle(mesh, target.Pose, indices[i], triangle);
            contact.Triangle(triangle);
        }
    } while (overflow);
    if (!std::isfinite(contact.Depth))
        return false;
    normal = Narrow(contact.Normal);
    depth = float(std::max(0.,contact.Depth));
    point = Point(target.Center + contact.Point);
    return true;
}

enum class Result { Miss, Hit, Invalid };

struct TriangleSupport final : PxGjkQuery::Support {
    PxTriangle Face;
    float getMargin() const override { return 0; }
    PxVec3 supportLocal(const PxVec3 &direction) const override {
        auto point = Face.verts[0];
        for (unsigned i = 1; i < 3; ++i)
            if (Face.verts[i].dot(direction) > point.dot(direction))
                point = Face.verts[i];
        return point;
    }
};

// A single PhysX mesh hit can be the floor along which the source slides.
// If it is discarded, test the remaining faces in the swept bounds so a
// wall belonging to that very same collider cannot disappear behind it.
bool BlockingFace(const Leaf &source, const Leaf &target, const Interval &interval,
                  const Segment &line, PxGeomSweepHit &best) {
    const auto &mesh = static_cast<const PxTriangleMeshGeometry &>(target.Geometry);
    const auto direction = Narrow(line.Unit);
    const PxTransform start(Narrow(interval.Start), source.Pose.q);
    const auto halfTravel = direction * (.5f * interval.Length);
    const PxBoxGeometry bounds(source.Bounds.getExtents() + halfTravel.abs() + PxVec3(.001f));
    const PxTransform box(start.p + source.Bounds.getCenter() + halfTravel);
    bool overflow = false, found = false;
    PxU32 offset = 0;
    do {
        PxU32 indices[128];
        const auto count = PxMeshQuery::findOverlapTriangleMesh(bounds, box, mesh, target.Pose,
                                                                indices, 128, offset, overflow);
        if (!count)
            break;
        offset += count;
        for (PxU32 i = 0; i < count; ++i) {
            TriangleSupport triangle;
            PxMeshQuery::getTriangle(mesh, target.Pose, indices[i], triangle.Face);
            PxVec3 normal;
            triangle.Face.normal(normal);
            if (normal.dot(direction) >= -1.e-5f)
                continue;
            PxGeomSweepHit hit;
            if (source.Geometry.getType() == PxGeometryType::eCONVEXMESH) {
                PxGjkQueryExt::ConvexMeshSupport hull(static_cast<const PxConvexMeshGeometry &>(source.Geometry));
                if (!PxGjkQuery::sweep(triangle, hull, PxTransform(PxIdentity), start, direction,
                                       interval.Length, hit.distance, hit.normal, hit.position))
                    continue;
                hit.flags = PxHitFlag::eDEFAULT;
            } else if (!PxMeshQuery::sweep(direction, interval.Length, source.Geometry, start,
                                            1, &triangle.Face, hit, SweepFlags))
                continue;
            hit.faceIndex = indices[i];
            if (!ResolveTriangle(source, target, interval, line.Unit, hit) ||
                hit.distance > interval.Length || hit.normal.normalize() == 0 ||
                hit.normal.dot(direction) >= -1.e-5f || (found && hit.distance >= best.distance))
                continue;
            found = true;
            best = hit;
        }
    } while (overflow);
    return found;
}

Result Cast(const Leaf &source, const Leaf &target, const Segment &line, bool reportOverlap, ShapeHit &hit) {
    Interval interval;
    if (!interval.Clip(source.Center, line, target, &source))
        return Result::Miss;
    const PxTransform start(Narrow(interval.Start), source.Pose.q);
    const auto direction = Narrow(line.Unit);
    const bool triangleMesh = target.Geometry.getType() == PxGeometryType::eTRIANGLEMESH;
    bool grazing = false;
    if (interval.Offset == 0) {
        PxVec3 normal;
        float depth;
        const bool roundedMesh = triangleMesh && (source.Geometry.getType() == PxGeometryType::eCAPSULE ||
                                                   source.Geometry.getType() == PxGeometryType::eSPHERE);
        const bool touching = roundedMesh ? MeshContact(source, target, interval.Start, normal, depth, hit.Position)
            : CapOnFace(source, target, start.p, normal, depth) ||
              PxGeometryQuery::computePenetration(normal, depth, source.Geometry, start, target.Geometry, target.Pose);
        if (touching) {
            if (!std::isfinite(depth) || !normal.isFinite() || normal.normalize() == 0)
                return Result::Invalid;
            hit.InitialOverlap = reportOverlap && depth > OverlapTolerance;
            grazing = !hit.InitialOverlap && (normal.dot(direction) >= -1.e-5f ||
                                               Grazes(source, target, interval.Start, line.Unit, normal));
            if (!grazing) {
                hit.PenetrationDepth = hit.InitialOverlap ? depth : 0;
                hit.Normal = FromPx(normal);
                if (reportOverlap && !roundedMesh &&
                    !ContactPoint(source, target, start, normal, depth, hit.Position))
                    return Result::Invalid;
                return Result::Hit;
            }
        }
    }
    if (line.Length == 0)
        return Result::Miss;
    PxGeomSweepHit contact;
    if (!grazing) {
        if (!PxGeometryQuery::sweep(direction, interval.Length, source.Geometry, start, target.Geometry,
                                    target.Pose, contact, SweepFlags))
            return Result::Miss;
        if (!contact.normal.isFinite() || !std::isfinite(contact.distance) || contact.normal.normalize() == 0)
            return Result::Invalid;
        grazing = !ResolveTriangle(source, target, interval, line.Unit, contact) ||
                  contact.distance > interval.Length || contact.normal.dot(direction) >= -1.e-5f ||
                  Grazes(source, target, interval.Start, line.Unit, contact.normal);
    }
    if (grazing && (!triangleMesh || !BlockingFace(source, target, interval, line, contact)))
        return Result::Miss;
    hit.Distance = std::clamp(interval.Offset + contact.distance, 0., line.Length);
    hit.Fraction = hit.Distance / line.Length;
    hit.Normal = FromPx(contact.normal);
    if (reportOverlap) {
        if (contact.flags & PxHitFlag::ePOSITION)
            hit.Position = OnTarget(target, contact.position);
        else if (!ContactPoint(source, target, start, contact.normal, 0, hit.Position))
            return Result::Invalid;
        if (!Finite(hit.Position))
            return Result::Invalid;
    }
    return Result::Hit;
}
} // namespace

// Preserve body/leaf order, including for equal hits and the first error.
// A world with no queries never builds the cache. Structural edits clear it
// before releasing a body. Steps only invalidate the moving entries.
const std::vector<QueryBounds> &PxWorld::QueryLeaves() const {
    if (Leaves.empty()) {
        MovingLeaves.clear();
        Leaves.reserve(Bodies.size());
        for (const auto &[key, body] : Bodies) {
            for (size_t i = 0; i < body.Shapes.size(); ++i) {
                const auto leaf = Attached(body, i);
                if (body.Settings.Motion != MotionType::Static)
                    MovingLeaves.push_back(Leaves.size());
                Leaves.push_back({leaf.Center, leaf.Bounds, &body, i});
            }
        }
    } else if (RefreshMoving) {
        for (auto index : MovingLeaves) {
            auto &entry = Leaves[index];
            const auto leaf = Attached(*entry.Body, entry.Index);
            entry.Center = leaf.Center;
            entry.Box = leaf.Bounds;
        }
    }
    RefreshMoving = false;
    return Leaves;
}

bool PxWorld::Sweep(uint64_t key, Vector3d displacement, double &safeFraction, std::string &error) const {
    safeFraction = 0;
    error.clear();
    const auto found = Bodies.find(key);
    const Segment line(displacement);
    if (found == Bodies.end() || !line.ValidCast()) {
        error = "PhysX Sweep requires an existing body and a finite representable displacement";
        return false;
    }
    const auto &sourceBody = found->second;
    bool solid = false;
    double nearest = 1;
    for (size_t i = 0; i < sourceBody.Shapes.size(); ++i) {
        const auto &from = sourceBody.Settings.Shapes[i];
        if (from.Trigger)
            continue;
        if (from.Type == ShapeType::TriangleMesh) {
            error = "PhysX Sweep requires convex solid source shapes";
            return false;
        }
        solid = true;
        if (line.Length == 0 || nearest == 0)
            continue;
        const auto source = Attached(sourceBody, i);
        const QueryRange range(source.Center, line, &source);
        for (const auto &entry : QueryLeaves()) {
            if (entry.Body == &sourceBody || !range.Touches(entry))
                continue;
            const auto &to = entry.Body->Settings.Shapes[entry.Index];
            if (to.Trigger || !(from.Mask & (1u << to.Layer)) || !(to.Mask & (1u << from.Layer)))
                continue;
            ShapeHit hit;
            const auto result = Cast(source, Attached(*entry.Body, entry.Index), line, false, hit);
            if (result == Result::Invalid) {
                error = "PhysX Sweep received an invalid contact";
                return false;
            }
            if (result == Result::Hit)
                nearest = std::min(nearest, hit.Fraction);
        }
    }
    if (!solid) {
        error = "PhysX Sweep requires at least one non-trigger source shape";
        return false;
    }
    safeFraction = nearest;
    return true;
}

bool PxWorld::CastShape(const QueryShape &shape, Vector3d displacement, uint32_t mask, bool triggers,
                        std::vector<ShapeHit> &hits, std::string &error,
                        std::span<const uint64_t> ignoredColliders) const {
    hits.clear();
    error.clear();
    const Segment line(displacement);
    const auto origin = Wide(shape.Transform.Position);
    if (!ValidPose(shape.Transform) || !line.ValidCast() || !(origin + line.Delta).isFinite()) {
        error = "PhysX CastShape requires a valid pose and a finite representable displacement";
        return false;
    }
    if (!ValidPrimitive(shape, error) || !mask)
        return false;
    PxGeometryHolder geometry;
    auto rotation = ToPx(shape.Transform.Rotation);
    if (shape.Type == ShapeType::Box)
        geometry.storeAny(PxBoxGeometry(ToPx(shape.HalfExtents)));
    else if (shape.Type == ShapeType::Capsule && shape.HalfHeight > 0) {
        geometry.storeAny(PxCapsuleGeometry(shape.Radius, shape.HalfHeight));
        rotation = rotation * PxQuat(PxHalfPi, PxVec3(0, 0, 1));
    } else
        geometry.storeAny(PxSphereGeometry(shape.Radius));
    const Leaf source(geometry.any(), origin, rotation);
    const Filter filter{mask, triggers, ignoredColliders};
    const QueryRange range(origin, line, &source);
    for (const auto &entry : QueryLeaves()) {
        if (!range.Touches(entry))
            continue;
        const auto &shapeInfo = entry.Body->Settings.Shapes[entry.Index];
        if (!filter.Accept(shapeInfo))
            continue;
        ShapeHit hit;
        hit.Collider = shapeInfo.Collider;
        const auto result = Cast(source, Attached(*entry.Body, entry.Index), line, true, hit);
        if (result == Result::Invalid) {
            error = "PhysX CastShape could not resolve the contact for collider " + std::to_string(hit.Collider);
            hits.clear();
            return false;
        }
        if (result == Result::Hit)
            hits.push_back(hit);
    }
    std::sort(hits.begin(), hits.end(), [](const ShapeHit &a, const ShapeHit &b) {
        if (a.Fraction != b.Fraction)
            return a.Fraction < b.Fraction;
        if (a.PenetrationDepth != b.PenetrationDepth)
            return a.PenetrationDepth > b.PenetrationDepth;
        return a.Collider < b.Collider;
    });
    if (hits.size() > 1) {
        std::unordered_set<uint64_t> seen;
        std::erase_if(hits, [&](const ShapeHit &hit) { return !seen.insert(hit.Collider).second; });
    }
    return !hits.empty();
}

bool PxWorld::Raycast(WorldPoint origin, Vector3d displacement, uint32_t mask, bool triggers, RayHit &hit,
                      const std::vector<uint64_t> &ignoredColliders) const {
    hit = {};
    const auto from = Wide(origin);
    const Segment line(displacement);
    if (!mask || !Finite(origin) || !(from + line.Delta).isFinite() ||
        !std::isfinite(line.Length) || line.Length <= 0)
        return false;
    const Filter filter{mask, triggers, ignoredColliders};
    const auto direction = Narrow(line.Unit);
    double nearest = std::numeric_limits<double>::infinity();
    const QueryRange range(from, line);
    for (const auto &entry : QueryLeaves()) {
        if (!range.Touches(entry))
            continue;
        const auto &shape = entry.Body->Settings.Shapes[entry.Index];
        if (!filter.Accept(shape))
            continue;
        const auto target = Attached(*entry.Body, entry.Index);
        Interval interval;
        if (!interval.Clip(from, line, target))
            continue;
        PxGeomRaycastHit ray;
        if (!PxGeometryQuery::raycast(Narrow(interval.Start), direction, target.Geometry, target.Pose,
                                      interval.Length, PxHitFlag::eDEFAULT, 1, &ray))
            continue;
        const auto point = target.Center + (interval.Start + line.Unit * double(ray.distance));
        const double order = line.Unit[line.Axis] < 0 ? -point[line.Axis] : point[line.Axis];
        if (!point.isFinite() || !ray.normal.isFinite() || order > nearest ||
            (order == nearest && hit.Collider <= shape.Collider))
            continue;
        nearest = order;
        const double distance = std::clamp(interval.Offset + ray.distance, 0., line.Length);
        hit = {shape.Collider, distance / line.Length, distance, Point(point), FromPx(ray.normal)};
    }
    return hit.Collider != 0;
}
} // namespace GPhysics::Detail
