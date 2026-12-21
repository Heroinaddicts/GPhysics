#include "TestBackend.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace {
using namespace GPhysics;

static_assert(std::is_same_v<decltype(RayHit::Position), WorldPoint>);
static_assert(std::is_same_v<decltype(RayHit::Fraction), double>);
static_assert(std::is_same_v<decltype(RayHit::Distance), double>);

constexpr double LongRayTolerance = 0.01; // Metres.
constexpr std::uint32_t TargetLayer = 3;
constexpr std::uint32_t TargetMask = 1u << TargetLayer;

struct Measurements {
    unsigned Hits = 0;
    double MaxDistanceError = 0;
    double MaxPositionError = 0;
    double MaxFractionErrorMetres = 0;
};

WorldPoint Along(WorldPoint origin, Vector3d unit, double distance) {
    return {origin.X + unit.X * distance, origin.Y + unit.Y * distance, origin.Z + unit.Z * distance};
}

void PutBox(World &world, std::uint64_t id, WorldPoint center, Vector3 halfExtents,
            std::uint32_t layer = TargetLayer, bool trigger = false) {
    Shape shape;
    shape.Collider = id;
    shape.HalfExtents = halfExtents;
    shape.Layer = layer;
    shape.Trigger = trigger;
    BodySettings body;
    body.Key = id;
    body.Transform.Position = center;
    body.Shapes = {shape};
    std::string error;
    if (!world.PutBody(body, error))
        throw std::runtime_error("Cannot place test box " + std::to_string(id) + ": " + error);
}

void ExpectHit(const World &world, WorldPoint origin, Vector3d displacement, std::uint32_t mask,
               bool triggers, const std::vector<std::uint64_t> &ignored, std::uint64_t expectedCollider,
               WorldPoint expectedPoint, double expectedDistance,
               const std::string &context, Measurements &measurements, double tolerance = LongRayTolerance) {
    RayHit hit;
    if (!world.Raycast(origin, displacement, mask, triggers, hit, ignored))
        throw std::runtime_error(context + ": missed collider " + std::to_string(expectedCollider));
    if (hit.Collider != expectedCollider)
        throw std::runtime_error(context + ": expected collider " + std::to_string(expectedCollider) +
                                 ", got " + std::to_string(hit.Collider));

    const double length = std::hypot(displacement.X, displacement.Y, displacement.Z);
    const double distanceError = std::abs(hit.Distance - expectedDistance);
    const double positionError = std::hypot(hit.Position.X - expectedPoint.X, hit.Position.Y - expectedPoint.Y,
                                            hit.Position.Z - expectedPoint.Z);
    const double fractionError = std::abs(hit.Fraction * length - expectedDistance);
    if (!(distanceError <= tolerance && positionError <= tolerance && fractionError <= tolerance))
        throw std::runtime_error(context + ": errors in metres: distance=" + std::to_string(distanceError) +
                                 ", position=" + std::to_string(positionError) +
                                 ", fraction*length=" + std::to_string(fractionError));
    ++measurements.Hits;
    measurements.MaxDistanceError = std::max(measurements.MaxDistanceError, distanceError);
    measurements.MaxPositionError = std::max(measurements.MaxPositionError, positionError);
    measurements.MaxFractionErrorMetres = std::max(measurements.MaxFractionErrorMetres, fractionError);
}

void LongPlaneHits(World &world, Measurements &measurements) {
    constexpr float halfDepth = 0.00390625f;
    for (double offset : {0.0, 10000.0, -10000.0, 100000.0, -100000.0}) {
        const WorldPoint origin{offset + 0.0031, -offset + 0.0019, offset - 0.0027};
        for (double length : {10000.0, 100000.0}) {
            for (double sign : {1.0, -1.0}) {
                const Vector3d unit{sign * 0.8, sign * -0.48, sign * 0.36};
                const Vector3d displacement{unit.X * length, unit.Y * length, unit.Z * length};
                const double nearest = length - 1.123456;
                const std::string context = "offset=" + std::to_string(offset) + ", signed length=" +
                                            std::to_string(sign * length);
                // The near X face lies on the reference ray at the given distance.
                const auto place = [&](std::uint64_t id, double distance, std::uint32_t layer, bool trigger) {
                    WorldPoint center = Along(origin, unit, distance);
                    center.X += sign * halfDepth;
                    PutBox(world, id, center, {halfDepth, 0.25f, 0.25f}, layer, trigger);
                };
                place(1, nearest + 0.083, TargetLayer, false);
                place(2, nearest + 0.042, TargetLayer, false);
                place(3, nearest + 0.019, TargetLayer, true);
                place(4, nearest, 2, false);
                const auto check = [&](std::uint32_t mask, bool triggers, const std::vector<std::uint64_t> &ignored,
                                       std::uint64_t id, double distance) {
                    ExpectHit(world, origin, displacement, mask, triggers, ignored, id, Along(origin, unit, distance),
                              distance, context, measurements);
                };
                check(0xffffffffu, true, {}, 4, nearest);
                check(TargetMask, true, {}, 3, nearest + 0.019);
                check(TargetMask, false, {}, 2, nearest + 0.042);
                check(TargetMask, false, {2}, 1, nearest + 0.083);
            }
        }
    }
}

void SegmentBoundaries(World &world, Measurements &measurements) {
    constexpr float halfDepth = 0.0005f;
    for (double offset : {100000.0, -100000.0}) {
        const WorldPoint origin{offset + 0.003, offset - 0.001, offset + 0.002};
        for (double sign : {-1.0, 1.0}) {
            const Vector3d unit{sign, 0, 0};
            const Vector3d displacement{sign * 10000.0, 0, 0};
            for (double seam : {512.0, 9728.0}) {
                for (double delta : {-0.002, 0.0, 0.002}) {
                    const double distance = seam + delta;
                    const auto face = Along(origin, unit, distance);
                    PutBox(world, 5, Along(face, unit, halfDepth), {halfDepth, 0.1f, 0.1f});
                    ExpectHit(world, origin, displacement, TargetMask, false, {}, 5, face, distance,
                              "seam=" + std::to_string(seam) + ", delta=" + std::to_string(delta) +
                              ", direction=" + std::to_string(sign) + ", offset=" + std::to_string(offset),
                              measurements);
                }
            }
        }
    }
}

void FilteredCompoundAcrossSegments(World &world, Measurements &measurements) {
    constexpr double anchor = 1024.0;
    constexpr float halfDepth = 1.0f / 4096.0f;
    const WorldPoint origin{100000.0031, -100000.0027, 100000.0019};
    for (double sign : {-1.0, 1.0}) {
        const Vector3d unit{sign, 0, 0};
        const Vector3d displacement{sign * 10000.0, 0, 0};
        for (double delta : {-1.0 / 512, 0.0, 1.0 / 512}) {
            const double target = 1536.0 + delta;
            BodySettings body;
            body.Key = 8;
            body.Transform.Position = Along(origin, unit, anchor);
            const auto addLeaf = [&](std::uint64_t id, double distance, std::uint32_t layer) {
                Shape leaf;
                leaf.Collider = id;
                leaf.Layer = layer;
                leaf.LocalPose.Position.X = static_cast<float>(sign * (distance - anchor + halfDepth));
                leaf.HalfExtents = {halfDepth, 0.5f, 0.5f};
                body.Shapes.push_back(leaf);
            };
            // A leaf behind the origin makes the compound bounds cover the start
            // of the ray even for queries which clip to the candidate body's box.
            addLeaf(81, -4.0, 2);
            addLeaf(82, 128.0, 2);
            addLeaf(83, 640.0, TargetLayer);
            addLeaf(84, target, TargetLayer);
            addLeaf(85, 1800.0, TargetLayer);
            std::string error;
            if (!world.PutBody(body, error))
                throw std::runtime_error("Cannot place multi-segment compound: " + error);
            const std::string context = "compound direction=" + std::to_string(sign) +
                                        ", seam offset=" + std::to_string(delta);
            const auto check = [&](std::uint32_t mask, const std::vector<std::uint64_t> &ignored,
                                   std::uint64_t id, double distance) {
                ExpectHit(world, origin, displacement, mask, false, ignored, id, Along(origin, unit, distance),
                          distance, context, measurements);
            };
            check(0xffffffffu, {}, 82, 128.0);
            check(TargetMask, {}, 83, 640.0);
            check(TargetMask, {83}, 84, target);
            check(TargetMask, {83, 84}, 85, 1800.0);
        }
    }
    world.RemoveBody(8);
}

void ThinBoxAtFarOrigin(World &world, Measurements &measurements) {
    // At 100 km one binary32 spacing is 7.8125 mm. Rounding the ray origin
    // moves X down and Y up, so the rounded ray misses even the outward-rounded
    // box bounds. The double ray passes through the middle of the box.
    constexpr double base = 100000.0, spacing = 1.0 / 128.0;
    constexpr float halfWidth = static_cast<float>(0.04 * spacing);
    constexpr double dx = 100.65 * spacing;
    const WorldPoint origin{base + 0.45 * spacing, base + 0.55 * spacing, base};
    const WorldPoint center{origin.X + dx, origin.Y + dx * 0.5, base};
    PutBox(world, 6, center, {halfWidth, halfWidth, 0.5f});
    const double entryX = dx - halfWidth;
    const WorldPoint face{origin.X + entryX, origin.Y + entryX * 0.5, base};
    const double distance = std::hypot(entryX, entryX * 0.5);
    ExpectHit(world, origin, {10000, 5000, 0}, TargetMask, false, {}, 6, face, distance,
              "long ray at sub-millimetre box at 100 km", measurements);
    ExpectHit(world, origin, {2, 1, 0}, TargetMask, false, {}, 6, face, distance,
              "short ray at sub-millimetre box at 100 km", measurements, 0.0001);
}

void ExtremeFiniteRays(World &world) {
    constexpr WorldPoint center{17.25, -3.0, 4.0};
    constexpr Vector3 halfExtents{1.5f, 0.5f, 0.75f};
    constexpr double length = 2.0e20;
    constexpr double relativeTolerance = 4 * std::numeric_limits<double>::epsilon();
    PutBox(world, 9, center, halfExtents);
    for (double sign : {-1.0, 1.0}) {
        const WorldPoint origin{sign * 1.0e20, center.Y + 0.125, center.Z - 0.25};
        // Both faces round to distance 1e20 in double. Obtain the surface
        // position from the box itself so cancellation in the query is visible.
        const WorldPoint face{center.X + sign * halfExtents.X, origin.Y, origin.Z};
        const double expectedDistance = std::abs(face.X - origin.X);
        const double expectedFraction = expectedDistance / length;
        RayHit hit;
        const std::string context = sign < 0 ? "ray from -1e20" : "ray from +1e20";
        if (!world.Raycast(origin, {-sign * length, 0, 0}, TargetMask, false, hit) || hit.Collider != 9)
            throw std::runtime_error(context + ": missed box near zero");
        const double positionError = std::hypot(hit.Position.X - face.X, hit.Position.Y - face.Y,
                                                hit.Position.Z - face.Z);
        if (!(positionError <= LongRayTolerance && std::abs(hit.Distance / expectedDistance - 1) <= relativeTolerance &&
              std::abs(hit.Fraction / expectedFraction - 1) <= relativeTolerance))
            throw std::runtime_error(context + ": incorrect surface or relative distance/fraction, hit X=" +
                                     std::to_string(hit.Position.X) + ", fraction=" + std::to_string(hit.Fraction) +
                                     ", distance=" + std::to_string(hit.Distance));
    }
    world.RemoveBody(9);
}

void ExpectMiss(const World &world, WorldPoint origin, Vector3d displacement, const std::string &description) {
    RayHit hit;
    hit.Collider = 13;
    hit.Distance = 2;
    hit.Fraction = 0.5;
    hit.Position = {1, 2, 3};
    hit.Normal = {0, 1, 0};
    if (world.Raycast(origin, displacement, TargetMask, true, hit) || hit.Collider != 0 ||
        hit.Distance != 0 || hit.Fraction != 0 || hit.Position.X != 0 || hit.Position.Y != 0 ||
        hit.Position.Z != 0 || hit.Normal.X != 0 || hit.Normal.Y != 0 || hit.Normal.Z != 0)
        throw std::runtime_error(description + ": expected miss with cleared output");
}

void SparseCompoundGap(World &world, Measurements &measurements) {
    BodySettings body;
    body.Key = 10;
    Shape first;
    first.Collider = 101;
    first.Layer = TargetLayer;
    first.HalfExtents = {0.25f, 0.25f, 0.25f};
    first.LocalPose.Position = {0, 0, -1};
    Shape last = first;
    last.Collider = 102;
    last.LocalPose.Position = {1.0e9f, 0, 1};
    body.Shapes = {first, last};
    std::string error;
    if (!world.PutBody(body, error))
        throw std::runtime_error("Cannot place sparse compound: " + error);
    ExpectHit(world, {0, 0, -3}, {0, 0, 6}, TargetMask, false, {}, 101, {0, 0, -1.25}, 1.75,
              "first sparse leaf", measurements);
    ExpectHit(world, {1.0e9, 0, -3}, {0, 0, 6}, TargetMask, false, {}, 102, {1.0e9, 0, 0.75}, 3.75,
              "last sparse leaf", measurements);
    ExpectMiss(world, {-2, 0, 0}, {1.0e9 + 4, 0, 0}, "empty gap between sparse compound leaves");
    world.RemoveBody(10);
}

void MissesClearOutput(World &world) {
    PutBox(world, 7, {0, 0, 0}, {0.25f, 0.25f, 0.25f});
    ExpectMiss(world, {-1, 2, 0}, {100000, 0, 0}, "clear miss");
    ExpectMiss(world, {-1, 0, 0}, {0.74, 0, 0}, "target beyond endpoint");
    ExpectMiss(world, {-1, 0, 0}, {}, "zero displacement");
    ExpectMiss(world, {-1, 0, 0}, {std::numeric_limits<double>::infinity(), 0, 0}, "infinite displacement");
    ExpectMiss(world, {std::numeric_limits<double>::quiet_NaN(), 0, 0}, {2, 0, 0}, "NaN origin");
}
} // namespace

int main() {
    try {
        std::string error;
        GPhysics::World world;
        if (!world.Initialize(error, nullptr, TestBackend))
            throw std::runtime_error(error);
        Measurements measurements;
        LongPlaneHits(world, measurements);
        for (std::uint64_t id = 1; id <= 4; ++id)
            world.RemoveBody(id);
        SegmentBoundaries(world, measurements);
        world.RemoveBody(5);
        FilteredCompoundAcrossSegments(world, measurements);
        ThinBoxAtFarOrigin(world, measurements);
        world.RemoveBody(6);
        ExtremeFiniteRays(world);
        SparseCompoundGap(world, measurements);
        MissesClearOutput(world);
        std::cout << "PASS " << measurements.Hits << " precision hits, 2 extreme ray hits and 6 miss/invalid cases;"
                  << " precision hit max errors (m): distance="
                  << measurements.MaxDistanceError << ", position=" << measurements.MaxPositionError
                  << ", fraction*length=" << measurements.MaxFractionErrorMetres << '\n';
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}
