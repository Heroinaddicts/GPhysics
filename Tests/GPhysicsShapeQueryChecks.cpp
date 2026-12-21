#include "TestBackend.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace GPhysics;

namespace {
void Check(bool ok, const std::string &why) {
    if (!ok)
        throw std::runtime_error(why);
}
bool Near(double a, double b, double tolerance = .001) { return std::abs(a - b) < tolerance; }

void ShapesAndFiltering() {
    World world;
    std::string error;
    std::vector<ShapeHit> hits(1);
    QueryShape query;
    query.Type = ShapeType::Sphere;
    query.Radius = .25f;
    constexpr double origin = 1.e8;
    query.Transform.Position = {origin, 0, 0};
    constexpr Vector3d segment{8, 0, 0};
    Check(!world.CastShape(query, segment, ~0u, false, hits, error) && !error.empty() && hits.empty(),
          "Uninitialized world must fail cleanly");
    Check(world.Initialize(error, nullptr, TestBackend), error);
    BodySettings body;
    body.Key = 1;
    body.Transform.Position = query.Transform.Position;
    for (unsigned i : {3, 1, 2}) {
        Shape shape;
        shape.Collider = 1000 + i;
        shape.LocalPose.Position.X = i * 2.f;
        shape.Layer = i;
        shape.Mask = 0;
        shape.Trigger = i == 1;
        body.Shapes.push_back(shape);
    }
    Check(world.PutBody(body, error), error);
    Check(world.CastShape(query, segment, ~0u, false, hits, error), error);
    Check(error.empty() && hits.size() == 2 && hits[0].Collider == 1002 && hits[1].Collider == 1003,
          "Wrong compound leaf, order or trigger filtering");
    const auto &h = hits.front();
    Check(Near(h.Distance, 3.25) && Near(h.Fraction, 3.25 / 8) && Near(h.Position.X - origin, 3.5) &&
              h.Normal.X < -.999 && !h.InitialOverlap && h.PenetrationDepth == 0,
          "World-space point, normal or fraction incorrect");
    Check(world.CastShape(query, segment, 2, true, hits, error) && hits.size() == 1 && hits[0].Collider == 1001,
          "Explicit layer and trigger inclusion failed");
    const std::uint64_t exclude[] = {1002, 1002, 777};
    Check(world.CastShape(query, segment, ~0u, false, hits, error, exclude) &&
              hits.size() == 1 && hits[0].Collider == 1003, "Ignoring one leaf excluded its siblings");
    Check(!world.CastShape(query, segment, 0, true, hits, error) && hits.empty() && error.empty(),
          "Zero mask must miss cleanly");
    const float k = std::sqrt(.5f);
    query.Transform.Rotation = {0, 0, k, k};
    query.Type = ShapeType::Capsule;
    query.HalfHeight = .75f;
    Check(world.CastShape(query, segment, ~0u, false, hits, error) && Near(hits[0].Distance, 2.5),
          "Capsule axis did not rotate");
    query.Type = ShapeType::Box;
    query.HalfExtents = {.1f, .6f, .1f};
    Check(world.CastShape(query, segment, ~0u, false, hits, error) && Near(hits[0].Distance, 2.9),
          "Rotated box distance failed");
    query.HalfExtents.Z = -1;
    Check(!world.CastShape(query, segment, ~0u, false, hits, error) && hits.empty() && !error.empty(),
          "Negative extent must error");
    query.Type = ShapeType::TriangleMesh;
    Check(!world.CastShape(query, segment, ~0u, false, hits, error) && !error.empty(),
          "Unsupported query primitive accepted");
    query.Type = ShapeType::Sphere;
    Check(!world.CastShape(query, {NAN, 0, 0}, ~0u, false, hits, error) && !error.empty(),
          "Invalid displacement accepted");
    query.Transform.Rotation = {0, 0, 0, 0};
    Check(!world.CastShape(query, {}, ~0u, false, hits, error) && !error.empty(),
          "Zero quaternion accepted");
}

void InitialContact() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    BodySettings body;
    body.Key = 1;
    body.Shapes.push_back(Shape{.Collider = 31});
    Check(world.PutBody(body, error), error);
    QueryShape sphere;
    sphere.Type = ShapeType::Sphere;
    sphere.Transform.Position.X = -1;
    std::vector<ShapeHit> hits;
    for (auto displacement : {Vector3d{}, Vector3d{-1, 0, 0}, Vector3d{0, 1, 0}})
        Check(!world.CastShape(sphere, displacement, ~0u, false, hits, error) && hits.empty() && error.empty(),
              "Resting, separating or sliding contact blocked motion");
    Check(world.CastShape(sphere, {1, 0, 0}, ~0u, false, hits, error) &&
              !hits[0].InitialOverlap && Near(hits[0].Fraction, 0), "Closing contact at start missed");
    sphere.Transform.Position.X += .12;
    for (auto displacement : {Vector3d{}, Vector3d{-1, 0, 0}, Vector3d{1, 0, 0}}) {
        Check(world.CastShape(sphere, displacement, ~0u, false, hits, error) && hits.size() == 1, error);
        const auto &h = hits[0];
        Check(h.InitialOverlap && h.Fraction == 0 && h.Distance == 0 && Near(h.PenetrationDepth, .12) &&
                  h.Normal.X < -.999 && Near(h.Position.X, -.5), "Initial penetration or depth lost");
    }
    for (unsigned id : {3, 2}) {
        body.Key = id;
        body.Shapes[0].Collider = id;
        body.Transform.Position.X = -.2;
        Check(world.PutBody(body, error), error);
    }
    Check(world.CastShape(sphere, {}, ~0u, false, hits, error) && hits.size() == 3 &&
              hits[0].Collider == 2 && hits[1].Collider == 3 && hits[2].Collider == 31,
          "Overlap must sort by depth then ID");
}

void GrazingAndThinWalls() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    BodySettings obstacle;
    obstacle.Key = 1;
    obstacle.Shapes = {Shape{.Collider = 11}};
    BodySettings wall;
    wall.Key = 2;
    wall.Transform.Position = {2, 0, 1};
    wall.Shapes = {Shape{.Collider = 12}};
    wall.Shapes.front().HalfExtents = {.001f, 2, 2};
    Check(world.PutBody(wall, error), error);

    std::vector<ShapeHit> hits;
    QueryShape query;
    for (auto target : {ShapeType::Sphere, ShapeType::Capsule, ShapeType::Box}) {
        obstacle.Shapes.front().Type = target;
        Check(world.PutBody(obstacle, error), error);
        for (auto source : {ShapeType::Sphere, ShapeType::Capsule, ShapeType::Box}) {
            query.Type = source;
            query.Transform.Position = {-3, 0, 1};
            Check(world.CastShape(query, {6, 0, 0}, ~0u, false, hits, error) &&
                      hits.size() == 1 && hits[0].Collider == 12 && Near(hits[0].Distance, 4.499) &&
                      Near(hits[0].Position.X, 1.999) && hits[0].Normal.X < -.999,
                  "Mid-segment grazing contact hid the 2 mm wall");
            query.Transform.Position.Z -= .001;
            Check(world.CastShape(query, {6, 0, 0}, ~0u, false, hits, error) && hits.size() == 2 &&
                      hits[0].Collider == 11 && hits[1].Collider == 12 && hits[0].Normal.X < 0,
                  "A real 1 mm incursion must still hit both targets");
        }
    }
}

void OverlapAndLifetime() {
    std::string error;
    std::vector<ShapeHit> hits;
    for (int i = 0; i < 3; ++i) {
        World world;
        Check(world.Initialize(error, nullptr, TestBackend), error);
        BodySettings body;
        body.Key = 7;
        body.Motion = MotionType::Dynamic;
        body.Transform.Position = {1.e5, 2, -1.e5};
        body.Shapes = {Shape{.Collider = 0x100000000ULL + 42, .Type = ShapeType::Sphere}};
        Check(world.PutBody(body, error), error);
        QueryShape query;
        query.Type = ShapeType::Capsule;
        query.HalfHeight = 0;
        query.Transform = body.Transform;
        BodyState before, after;
        Check(world.GetBodyState(7, before), "Missing target");
        for (int j = 0; j < 64; ++j) {
            Check(world.CastShape(query, {1, 2, 3}, ~0u, false, hits, error) && hits.size() == 1,
                  "Concentric spherical overlap missing");
            const auto &h = hits.front();
            const auto &c = body.Transform.Position;
            Check(h.InitialOverlap && h.Distance == 0 && h.Fraction == 0 && Near(h.PenetrationDepth, 1) &&
                      Near(std::hypot(h.Normal.X, h.Normal.Y, h.Normal.Z), 1) &&
                      Near(h.Position.X - c.X, .5 * h.Normal.X) && Near(h.Position.Y - c.Y, .5 * h.Normal.Y) &&
                      Near(h.Position.Z - c.Z, .5 * h.Normal.Z),
                  "Concentric sphere depth or target surface point is inaccurate");
        }
        Check(world.GetBodyState(7, after) && before.Transform == after.Transform &&
                  before.LinearVelocity == after.LinearVelocity && before.AngularVelocity == after.AngularVelocity &&
                  before.Active == after.Active, "Queries changed live target state");
        std::vector<Contact> events;
        Check(world.Step(.01f, events, error) && events.empty(), "Transient geometry leaked a contact");
        world.RemoveBody(7);
        Check(!world.CastShape(query, {}, ~0u, false, hits, error) && hits.empty() && error.empty(),
              "Removed target survived in query state");
    }
}

void StableOrderAndFilters() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    QueryShape query;
    query.Type = ShapeType::Sphere;
    query.Transform.Position = {100000.25, -2, 0};
    BodySettings body;
    body.Transform.Position = {100002.25, -2, 0};
    constexpr uint64_t high = (1ULL << 44) + 5;
    constexpr uint64_t low = 5;
    std::vector<ShapeHit> hits;
    for (auto id : {high, low, high}) {
        body.Key = id;
        body.Shapes = {Shape{.Collider = id}};
        body.Shapes.front().Layer = 31;
        Check(world.PutBody(body, error), error);
    }
    constexpr auto layer = 1u << 31;
    Check(world.CastShape(query, {1, 0, 0}, layer, false, hits, error) && hits.size() == 2 &&
              hits[0].Collider == low && hits[1].Collider == high && hits[0].Fraction == hits[1].Fraction &&
              Near(hits[0].Fraction, 1) && Near(hits[0].Position.X, 100001.75),
          "Tied endpoint hits did not retain 64-bit collider order");
    query.Transform.Position.X += 1.25;
    const uint64_t ignored[]{low};
    Check(world.CastShape(query, {}, layer, false, hits, error, ignored) && hits.size() == 1 &&
              hits[0].Collider == high && hits[0].InitialOverlap && Near(hits[0].PenetrationDepth, .25),
          "Overlap did not respect the exclusion list");
    Check(!world.CastShape(query, {}, 1, true, hits, error) && hits.empty() && error.empty(),
          "Overlap ignored the query mask");
    body.Shapes.front().Trigger = true;
    Check(world.PutBody(body, error), error);
    Check(!world.CastShape(query, {}, layer, false, hits, error, ignored) && hits.empty() && error.empty(),
          "Excluded trigger produced an overlap");
    Check(world.CastShape(query, {}, layer, true, hits, error, ignored) &&
              hits.size() == 1 && hits[0].Collider == high, "Trigger overlap missing");
}

void RotatedOverlapAndMovingTarget() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    BodySettings body;
    body.Key = 17;
    body.Motion = MotionType::Kinematic;
    body.Shapes = {Shape{.Collider = 29}, Shape{.Collider = 30}};
    body.Shapes.front().LocalPose.Position = {0, 1.25f, 0};
    body.Shapes.back().LocalPose.Position = {0, -4, 0};
    Check(world.PutBody(body, error), error);
    const auto k = std::sqrt(.5f);
    const WorldPose pose{{100000.25, 2, -100000.25}, {0, 0, k, k}};
    Check(world.SetPose(body.Key, pose, false, 0), "Could not rotate compound target");
    std::vector<ShapeHit> hits;
    QueryShape query;
    query.Transform.Position = pose.Position;
    query.Radius = .25f;
    query.HalfHeight = .75f;
    query.HalfExtents = {.25f, 1, .25f};
    for (auto type : {ShapeType::Capsule, ShapeType::Box}) {
        query.Type = type;
        query.Transform.Rotation = {};
        Check(!world.CastShape(query, {}, ~0u, false, hits, error) && error.empty(),
              "Upright primitive should fit between the leaves");
        query.Transform.Rotation = pose.Rotation;
        Check(world.CastShape(query, {}, ~0u, false, hits, error) && hits.size() == 1 &&
                  hits.front().Collider == 29 && hits.front().InitialOverlap &&
                  Near(hits.front().PenetrationDepth, .25) && hits.front().Normal.X > .999 &&
                  Near(hits.front().Position.X, pose.Position.X - .75),
              "Rotated overlap used the original target pose or the wrong contact side");
        Check(world.CastShape(query, {5, 0, 0}, ~0u, false, hits, error) && hits.size() == 2 &&
                  hits[0].InitialOverlap && hits[0].Collider == 29 && hits[1].Collider == 30 &&
                  Near(hits[1].Distance, 2.5) && hits[1].Normal.X < -.999,
              "Starting overlap hid the later hit on the same compound");
    }
}

void TiltedTangentAndContact() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    BodySettings slope;
    slope.Key = 1;
    slope.Transform = {{.555, -.74, 0}, {0, 0, std::sqrt(.1f), std::sqrt(.9f)}};
    slope.Shapes = {Shape{.Collider = 1}};
    slope.Shapes.front().HalfExtents = {2.5f, .5f, 2.5f};
    Check(world.PutBody(slope, error), error);
    QueryShape capsule;
    capsule.Type = ShapeType::Capsule;
    capsule.HalfHeight = .375f;
    capsule.Radius = .125f;
    std::vector<ShapeHit> hits;
    for (auto d : {Vector3d{}, Vector3d{.4, .3, 0}, Vector3d{-.4, -.3, 0}, Vector3d{-.3, .4, 0}})
        Check(!world.CastShape(capsule, d, ~0u, false, hits, error) && hits.empty() && error.empty(),
              "Tangent or separating capsule on incline was blocked");
    Check(world.CastShape(capsule, {.3, -.4, 0}, ~0u, false, hits, error) &&
              hits.size() == 1 && !hits[0].InitialOverlap && hits[0].Fraction == 0 &&
              Near(hits[0].Normal.X, -.6) && Near(hits[0].Normal.Y, .8) &&
              Near(hits[0].Position.X, .075) && Near(hits[0].Position.Y, -.475),
          "Closing contact should start at zero, with point and outward normal on the incline");
    capsule.Transform.Position = {.00003, -.00004, 0};
    Check(!world.CastShape(capsule, {}, ~0u, false, hits, error) && hits.empty() && error.empty(),
          "Sub-tolerance overlap should not be reported");
    capsule.Transform.Position = {.00012, -.00016, 0};
    Check(world.CastShape(capsule, {-.3, .4, 0}, ~0u, false, hits, error) &&
              hits.size() == 1 && hits[0].InitialOverlap && Near(hits[0].PenetrationDepth, .0002, .00001),
          "Real penetration must survive a separating cast");
}

void InvalidInputs() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    std::vector<ShapeHit> hits;
    auto reject = [&](QueryShape shape, Vector3d displacement = {}) {
        error.clear();
        hits.resize(1);
        Check(!world.CastShape(shape, displacement, ~0u, false, hits, error) && hits.empty() && !error.empty(),
              "Invalid query should fail with a diagnostic and clear old hits");
    };
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    reject({}, {0, inf, 0});
    reject({}, {0, 0, 1.e30});
    reject({}, {1.e-100, 0, 0});
    QueryShape q;
    q.Transform.Position.Y = inf;
    reject(q);
    q.Transform = {};
    q.Transform.Rotation.W = nan;
    reject(q);
    q.Transform.Rotation.W = .8f;
    reject(q);
    q.Transform = {};
    q.Type = ShapeType::ConvexHull;
    reject(q);
    q.Type = ShapeType::Box;
    q.HalfExtents.X = nan;
    reject(q);
    q.Type = ShapeType::Sphere;
    q.Radius = inf;
    reject(q);
    q.Radius = 0;
    reject(q);
    q.Type = ShapeType::Capsule;
    q.Radius = .25f;
    q.HalfHeight = -1;
    reject(q);
    q.HalfHeight = nan;
    reject(q);
    Check(!world.CastShape({}, {}, ~0u, false, hits, error) && hits.empty() && error.empty(),
          "Valid miss should clear the preceding error");
}

void TriangleSurface() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    const MeshGeometry mesh{{{-2, 0, -2}, {-2, 0, 2}, {2, 0, 2}, {2, 0, -2}}, {0, 1, 2, 0, 2, 3}};
    BodySettings body;
    body.Key = 1;
    Shape shape;
    shape.Collider = 48;
    shape.Type = ShapeType::TriangleMesh;
    shape.Mesh = &mesh;
    shape.GeometryRevision = 1;
    body.Shapes.push_back(shape);
    Check(world.PutBody(body, error), error);
    QueryShape box;
    box.Transform.Position.Y = 2;
    std::vector<ShapeHit> hits;
    Check(world.CastShape(box, {0, -4, 0}, ~0u, false, hits, error) && hits.size() == 1 &&
              hits[0].Collider == 48 && hits[0].Normal.Y > .99 && Near(hits[0].Distance, 1.5),
          "Triangle surface missing or shared edge duplicated");
    body.Key = 2;
    body.Transform.Position.Y = -1;
    body.Shapes.front().Collider = 49;
    Check(world.PutBody(body, error), error);
    box.Transform.Position.Y = .375;
    Check(world.CastShape(box, {0, -2, 0}, ~0u, false, hits, error) && hits.size() == 2 &&
              hits[0].Collider == 48 && hits[0].InitialOverlap && Near(hits[0].PenetrationDepth, .125) &&
              hits[1].Collider == 49 && Near(hits[1].Position.Y, -1),
          "Shared geometry lost its per-body overlap or later hit");
}
} // namespace

int main() {
    try {
        ShapesAndFiltering();
        InitialContact();
        TriangleSurface();
        GrazingAndThinWalls();
        OverlapAndLifetime();
        StableOrderAndFilters();
        RotatedOverlapAndMovingTarget();
        InvalidInputs();
        TiltedTangentAndContact();
    } catch (const std::exception &failure) {
        std::cerr << failure.what() << '\n';
        return 1;
    }
}
