#include "TestBackend.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {
using namespace GPhysics;

void Check(bool ok, const std::string &message) {
    if (!ok)
        throw std::runtime_error(message);
}

Shape Box(uint64_t id, Vector3 halfExtents, Vector3 offset = {}) {
    Shape shape;
    shape.Collider = id;
    shape.HalfExtents = halfExtents;
    shape.LocalPose.Position = offset;
    return shape;
}

Shape Capsule(uint64_t id) {
    Shape shape;
    shape.Collider = id;
    shape.Type = ShapeType::Capsule;
    shape.HalfHeight = .6f;
    shape.Radius = .4f;
    return shape;
}

void Put(World &world, uint64_t key, WorldPoint position, std::vector<Shape> shapes,
         MotionType motion = MotionType::Static) {
    BodySettings body;
    body.Key = key;
    body.Motion = motion;
    body.Transform.Position = position;
    body.Shapes = std::move(shapes);
    std::string error;
    Check(world.PutBody(body, error), error);
}

void Expect(const World &world, Vector3d delta, double expected, const std::string &label,
            double tolerance = 0) {
    double fraction = -1;
    std::string error = "stale";
    const bool ok = world.Sweep(1, delta, fraction, error);
    Check(ok && error.empty() && fraction >= 0 && fraction <= 1 &&
              std::abs(fraction - expected) <= tolerance,
          label + ": expected " + std::to_string(expected) + ", got " + std::to_string(fraction) + " " + error);
}

void Reject(const World &world, Vector3d delta) {
    double fraction = 1;
    std::string error;
    Check(!world.Sweep(1, delta, fraction, error) && !error.empty() && fraction == 0,
          "Invalid sweep succeeded or failed without resetting its outputs");
}

void GroundAndWall(double anchor) {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    Put(world, 1, {anchor, 1, -anchor}, {Capsule(11)}, MotionType::Kinematic);
    Put(world, 2, {anchor, -.5, -anchor}, {Box(21, {16, .5f, 16})});
    Expect(world, {4, 0, 0}, 1, "tangent at rest");
    Expect(world, {0, -1, 0}, 0, "inward at rest");
    const WorldPose start{{anchor + .0005, .997, -anchor}, {}};
    Check(world.SetPose(1, start, false, 0), "Could not update sweep pose");
    Expect(world, {3, 0, -2}, 1, "tangent with shallow penetration");
    Expect(world, {1, .01, 0}, 1, "separating with shallow penetration");
    Expect(world, {1, -.01, 0}, 0, "increasing penetration");
    // No center ray can hit this 2 mm thick wall; only the capsule's side reaches it.
    Put(world, 3, {anchor + 3.0005, 1, -anchor + .25}, {Box(31, {.001f, .2f, .05f})});
    const double distance = 3 - .001 - std::sqrt(.4 * .4 - .2 * .2);
    Expect(world, {6, 0, 0}, distance / 6, "capsule side vs thin wall", .0001);
    BodyState after;
    Check(world.GetBodyState(1, after) && after.Transform.Position == start.Position &&
              after.LinearVelocity == Vector3{} && after.AngularVelocity == Vector3{},
          "Sweep changed the source body");
}

void CompoundFilters() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    auto solid = Box(0x100000011ULL, {.25f, .2f, .1f}, {.5f, 0, 0});
    solid.Layer = 31;
    solid.Mask = 1u << 3;
    auto sensor = Box(12, {.25f, .2f, .1f}, {1.25f, 0, 0});
    sensor.Trigger = true;
    sensor.Layer = solid.Layer;
    sensor.Mask = solid.Mask;
    Put(world, 1, {}, {sensor, solid}, MotionType::Dynamic);
    auto wall = Box(0x200000011ULL, {.01f, 2, 2}, {4, 0, 0});
    wall.Layer = 3;
    wall.Mask = 1u << 31;
    auto ignored = wall;
    ignored.Collider = 22;
    ignored.LocalPose.Position.X = 1.5f;
    ignored.Trigger = true;
    auto wrongLayer = wall;
    wrongLayer.Collider = 23;
    wrongLayer.LocalPose.Position.X = 2;
    wrongLayer.Layer = 4;
    auto excludesSource = wall;
    excludesSource.Collider = 24;
    excludesSource.LocalPose.Position.X = 3;
    excludesSource.Mask = 1;
    Put(world, 2, {}, {ignored, wrongLayer, wall, excludesSource});
    Expect(world, {6, 1, -1}, (4 - .01 - .75) / 6, "filtered compound leaves", .00005);
    Put(world, 3, {3.5, 0, 0}, {Box(33, {.1f, 1, 1})});
    Expect(world, {6, 0, 0}, (4 - .01 - .75) / 6, "source mask", .00005);
    wall.LocalPose.Position.X = 3.5f;
    wall.Collider = 34;
    Put(world, 3, {}, {wall}, MotionType::Kinematic);
    Expect(world, {6, 0, 0}, (3.5 - .01 - .75) / 6, "earliest valid body", .00005);
    world.RemoveBody(3);
    world.RemoveBody(2);
    Expect(world, {6, 0, 0}, 1, "self exclusion");
}

void LivePose() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    world.SetGravity({});
    Put(world, 1, {}, {Capsule(11)}, MotionType::Dynamic);
    Put(world, 2, {2, 0, 0}, {Box(21, {.001f, 2, 2})});
    Check(world.SetVelocity(1, {4, 0, 0}, {}), "Could not set velocity");
    std::vector<Contact> contacts;
    Check(world.Step(.125f, contacts, error) && contacts.empty(), "Unexpected initial contact");
    BodyState before, after;
    Check(world.GetBodyState(1, before) && before.Transform.Position.X > .4, "Source did not advance");
    const double gap = 2 - .001 - .4 - before.Transform.Position.X;
    Expect(world, {4, 0, 0}, gap / 4, "live simulated pose", .00005);
    Check(world.GetBodyState(1, after) && before.Transform == after.Transform &&
              before.LinearVelocity == after.LinearVelocity && before.AngularVelocity == after.AngularVelocity &&
              before.Active == after.Active, "Query changed simulated state");
    Check(world.Step(.01f, contacts, error) && contacts.empty(), "Query generated simulation contacts");
    Check(world.SetPose(1, {{1.599, 0, 0}, {}}, false, 0), "Wall contact pose");
    Expect(world, {1, 0, 0}, 0, "wall contact inward", 1.e-6);
    Expect(world, {0, 0, 1}, 1, "wall contact tangent");
    Expect(world, {-1, 0, 0}, 1, "wall contact separating");
}

void TangentMotion() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    Put(world, 2, {0, -.5, 0}, {Box(21, {100, .5f, 100})});
    for (const Shape &shape : {Capsule(11), Box(12, {.3f, 1.f, .3f})}) {
        Put(world, 1, {}, {shape}, MotionType::Dynamic);
        for (double y : {1., .9999, .995})
            for (double x : {-86.25, -6.7, 17.204, 82.05}) {
                Check(world.SetPose(1, {{x, y, -35.263}, {}}, false, 0), "Offset pose");
                Expect(world, {1, 0, 2}, 1, "off-center floor tangent");
                Expect(world, {-1, 0, -2}, 1, "reverse floor tangent");
                Expect(world, {0, -.02, 0}, 0, "off-center floor inward");
            }
    }
    // Rotate both shapes and the tangent. No axis is designated as 'up'.
    const Quaternion tilt{0, 0, std::sqrt(.1f), std::sqrt(.9f)};
    Put(world, 1, {}, {Capsule(11)}, MotionType::Kinematic);
    Check(world.SetPose(2, {{.3, -.4, 0}, tilt}, false, 0), "Tilted floor");
    Check(world.SetPose(1, {{-.5982, .7976, 0}, tilt}, false, 0), "Tilted capsule");
    Expect(world, {.8, .6, 1}, 1, "rotated tangent");
    Expect(world, {-.8, -.6, -1}, 1, "reverse rotated tangent");
    Expect(world, {.6, -.8, 0}, 0, "rotated inward");
}

void UprightCapsuleOnSlope() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    auto capsule = Capsule(11);
    capsule.Radius = .125f;
    capsule.HalfHeight = .375f;
    BodySettings body;
    body.Key = 1;
    body.Motion = MotionType::Dynamic;
    body.AllowedDOFs = 7;
    body.GravityFactor = 0;
    body.Shapes = {capsule};
    Check(world.PutBody(body, error), error);
    // A one-ulp change during normalization can move the apparent contact to
    // t=0.260618 uphill or t=0.622120 downhill. Both paths are tangential.
    BodySettings slope;
    slope.Key = 2;
    slope.Transform.Position = {.555, -.74, 0};
    slope.Shapes = {Box(21, {2.5f, .5f, 2.5f})};
    const float z = float(std::sqrt(.1)), w = float(std::sqrt(.9));
    for (Quaternion q : {Quaternion{0, 0, std::nextafter(z, 1.f), w}, Quaternion{0, 0, z, w},
                         Quaternion{0, 0, z, std::nextafter(w, 0.f)}}) {
        slope.Transform.Rotation = q;
        Check(world.PutBody(slope, error), error);
        Expect(world, {.4, .3, 0}, 1, "upright capsule uphill");
        Expect(world, {-.4, -.3, 0}, 1, "upright capsule downhill");
        Expect(world, {.4, .299, 0}, 0, "upright capsule into slope", .0002);
        Put(world, 3, {.35, 0, 0}, {Box(31, {.001f, 1, 1})});
        Expect(world, {.4, .3, 0}, (.35 - .001 - .125) / .4, "thin wall above slope", .0001);
        world.RemoveBody(3);
    }
}

void RotationsAndMeshes() {
    World world;
    std::string error;
    Check(world.Initialize(error, nullptr, TestBackend), error);
    Put(world, 1, {}, {Box(11, {1, .1f, .25f})}, MotionType::Kinematic);
    Put(world, 2, {0, 0, -4}, {Box(21, {3, 2, .02f})});
    const float half = std::sqrt(.5f);
    Check(world.SetPose(1, {{}, {0, half, 0, half}}, false, 0), "Could not rotate sweep source");
    Expect(world, {0, 0, -8}, (4 - .02 - 1) / 8, "rotated body", .00005);
    world.RemoveBody(2);
    MeshGeometry plane{{{-4, 0, -4}, {4, 0, -4}, {4, 0, 4}, {-4, 0, 4}}, {0, 2, 1, 0, 3, 2}};
    Shape mesh;
    mesh.Collider = 22;
    mesh.Type = ShapeType::TriangleMesh;
    mesh.Mesh = &plane;
    mesh.GeometryRevision = 1;
    Put(world, 2, {0, -2, 0}, {mesh});
    auto sphere = Capsule(13);
    sphere.Type = ShapeType::Sphere;
    Put(world, 1, {}, {sphere}, MotionType::Dynamic);
    Expect(world, {1, -4, -1}, .4, "sphere vs triangle surface", .0001);
    Put(world, 1, {-.02, -1.003, 0}, {Capsule(13)}, MotionType::Dynamic);
    Expect(world, {2, 0, 0}, 1, "tangent across a triangle seam");
    auto corner = plane;
    corner.Vertices.insert(corner.Vertices.end(), {{1, 0, -4}, {1, 0, 4}, {1, 3, 4}, {1, 3, -4}});
    corner.Indices.insert(corner.Indices.end(), {4, 5, 6, 4, 6, 7});
    Shape cornerShape = mesh;
    cornerShape.Mesh = &corner;
    cornerShape.GeometryRevision = 2;
    Put(world, 2, {0, -2, 0}, {cornerShape});
    Expect(world, {2, 0, 0}, .31, "tangent floor hid a wall on the same mesh", .0001);
    Put(world, 2, {0, -2, 0}, {mesh});
    MeshGeometry hull{{{-1, -1, -1}, {1, -1, -1}, {0, -1, 1}, {0, 1, 0}},
                      {0, 1, 2, 0, 3, 1, 1, 3, 2, 2, 3, 0}};
    Shape convex = mesh;
    convex.Collider = 14;
    convex.Type = ShapeType::ConvexHull;
    convex.Mesh = &hull;
    Put(world, 1, {}, {convex}, MotionType::Dynamic);
    Expect(world, {0, -4, 0}, .25, "convex hull vs triangle surface", .0001);
    Put(world, 2, {0, -2, 0}, {cornerShape});
    Put(world, 1, {-1.02, -1.003, 0}, {convex}, MotionType::Dynamic);
    // The rightmost vertex sits 3 mm below the bottom edge of the wall.
    // The hull's sloping edge recedes 1.5 mm at the actual impact height.
    Expect(world, {2, 0, 0}, (1.02 + .0015) / 2,
           "convex floor tangent hid a wall on the same mesh", .0001);
    world.RemoveBody(2);
    Put(world, 1, {}, {mesh}, MotionType::Kinematic);
    Reject(world, {0, 1, 0});
}

void InvalidInputs() {
    World world;
    std::string error;
    Reject(world, {1, 0, 0});
    Check(world.Initialize(error, nullptr, TestBackend), error);
    Reject(world, {1, 0, 0});
    Put(world, 1, {}, {}, MotionType::Dynamic);
    Reject(world, {1, 0, 0});
    auto sensor = Capsule(11);
    sensor.Trigger = true;
    Put(world, 1, {}, {sensor});
    Reject(world, {1, 0, 0});
    Put(world, 1, {}, {Capsule(12)}, MotionType::Kinematic);
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    Reject(world, {nan, 0, 0});
    Reject(world, {0, nan, 0});
    Reject(world, {0, 0, nan});
    Reject(world, {std::numeric_limits<double>::max(), 0, 0});
    Expect(world, {}, 1, "zero translation");
    world.RemoveBody(1);
    Reject(world, {1, 0, 0});
}
}

int main() {
    try {
        InvalidInputs();
        for (double anchor : {0., 10000., 100000.})
            GroundAndWall(anchor);
        CompoundFilters();
        LivePose();
        TangentMotion();
        UprightCapsuleOnSlope();
        RotationsAndMeshes();
        std::cout << "PASS body sweep: ground, thin wall, compound filtering, rotations, meshes, invalid inputs\n";
    } catch (const std::exception &failure) {
        std::cerr << "FAIL: " << failure.what() << '\n';
        return 1;
    }
}
