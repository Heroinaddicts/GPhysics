#include "TestBackend.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace GPhysics;
constexpr float Dt = 1.f / 60;
constexpr float Radius = .38f, CapOffset = .53f;

void Check(bool ok, const std::string &reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

struct Fixture {
    World Physics;
    std::string Error;
    std::vector<Contact> Events;
    Fixture() { Check(Physics.Initialize(Error, nullptr, TestBackend), Error); }

    void Surface(const MeshGeometry &mesh, uint64_t id = 1, WorldPoint position = {}) {
        BodySettings floor;
        floor.Key = id;
        floor.Transform.Position = position;
        Shape surface;
        surface.Collider = id;
        surface.Type = ShapeType::TriangleMesh;
        surface.Mesh = &mesh;
        surface.GeometryRevision = id;
        floor.Shapes = {surface};
        Check(Physics.PutBody(floor, Error), Error);
    }

    void Floor(Quaternion rotation = {}) {
        BodySettings floor;
        floor.Key = 1;
        floor.Transform = {{0,-1,0},rotation};
        Shape shape;
        shape.Collider = 1;
        shape.HalfExtents = {10,1,10};
        floor.Shapes = {shape};
        Check(Physics.PutBody(floor, Error), Error);
    }

    void Capsule(WorldPoint feet, bool continuous, float half = CapOffset) {
        BodySettings body;
        body.Key = 10;
        body.Transform.Position = feet;
        body.Motion = MotionType::Dynamic;
        body.AllowedDOFs = 7;
        body.Mass = 74;
        body.Continuous = continuous;
        body.LinearDamping = .5f;
        Shape shape;
        shape.Type = ShapeType::Capsule;
        shape.Collider = body.Key;
        shape.Radius = Radius;
        shape.HalfHeight = half;
        shape.LocalPose.Position.Y = half + Radius;
        body.Shapes = {shape};
        Check(Physics.PutBody(body, Error), Error);
    }

    WorldPoint Step(Vector3 velocity = {}, bool command = true) {
        if (command)
            Check(Physics.SetVelocity(10, velocity, {}), "Velocity rejected");
        Check(Physics.Step(Dt, Events, Error), Error);
        BodyState state;
        Check(Physics.GetBodyState(10,state), "Missing capsule");
        return state.Transform.Position;
    }
};

QueryShape Probe(WorldPoint feet) {
    QueryShape shape;
    shape.Transform.Position = {feet.X, feet.Y + double(Radius + CapOffset), feet.Z};
    shape.Type = ShapeType::Capsule;
    shape.Radius = Radius;
    shape.HalfHeight = CapOffset;
    return shape;
}

// Very shallow convex ridge. Neither triangle contains the projection of
// the lower cap. The edge shared by both faces must supply the support.
MeshGeometry Ridge() {
    MeshGeometry mesh;
    for (float z : {-1.f,0.f,1.f})
        for (float x : {-1.f,1.f})
            mesh.Vertices.push_back({x, -.03125f*x + (z <= 0 ? .015625f : .00390625f)*z, z});
    mesh.Indices = {0,2,1, 1,2,3, 2,4,3, 3,4,5};
    return mesh;
}

void RidgeSupport(bool continuous) {
    Fixture f;
    f.Surface(Ridge());
    WorldPoint feet{0, -.0025, -.003};
    std::vector<ShapeHit> hits;
    Check(f.Physics.CastShape(Probe(feet), {}, ~0u, true, hits, f.Error) &&
          hits.size() == 1 && hits[0].InitialOverlap && hits[0].Normal.Y > .99f &&
          hits[0].PenetrationDepth > .002 && hits[0].PenetrationDepth < .004,
          "Shallow shared edge lost its support overlap");
    f.Capsule(feet, continuous);
    for (int frame=0; frame<180; ++frame) {
        const auto p = f.Step();
        Check(p.Y > -.004 && p.Y < .01, "Capsule sank through a shallow mesh ridge");
        if (frame == 0)
            Check(!f.Events.empty() && f.Events[0].Normal.Y > .99f, "Lost initial edge contact");
    }
}

void TouchingFace() {
    Fixture f;
    constexpr float xGrade = -.009765625f, zGrade = .005859375f;
    MeshGeometry mesh;
    for (float z : {-1.f,1.f})
        for (float x : {-1.f,1.f})
            mesh.Vertices.push_back({x, xGrade*x + zGrade*z, z});
    mesh.Indices = {0,2,1, 1,2,3};
    f.Surface(mesh);
    const double norm = std::sqrt(1. + xGrade*xGrade + zGrade*zGrade);
    for (double gap : {-.000003, -.000008, -.00004, 0.}) {
        WorldPoint feet{.1, xGrade*.1 + Radius*(norm-1) + gap, 0};
        std::vector<ShapeHit> hits;
        const auto probe = Probe(feet);
        if (f.Physics.CastShape(probe, {.03,0,.08}, ~0u, true, hits, f.Error))
            Check(!hits[0].InitialOverlap && hits[0].Normal.Y > .999f,
                  "Triangle face reported the inverse sweep as a wall normal");
        Check(f.Error.empty(), f.Error);
        Check(f.Physics.CastShape(probe, {0,-.01,0}, ~0u, true, hits, f.Error) &&
              hits[0].Fraction <= .001 && hits[0].Normal.Y > .999f,
              "Closing motion missed a real support face");
    }
    // A vertical mesh at true zero clearance still blocks its inward motion.
    f.Surface({{{-2,-2,Radius},{-2,2,Radius},{2,2,Radius},{2,-2,Radius}},
               {0,1,2,0,2,3}}, 2);
    std::vector<ShapeHit> hits;
    Check(f.Physics.CastShape(Probe({0,.02,0}), {.02,0,.04}, ~0u, true, hits, f.Error) &&
          hits[0].Collider == 2 && hits[0].Fraction < .0001 && hits[0].Normal.Z < -.999f,
          "An actual touching wall was ignored or got a false normal");
}

void RidgeDepth() {
    Fixture f;
    f.Surface(Ridge());
    QueryShape shape;
    shape.Type = ShapeType::Capsule;
    shape.Radius = .32f;
    shape.HalfHeight = .56f;
    // The closest feature is the shared edge (x, -x/32, 0). Set the
    // distance from the lower sphere centre to that line analytically.
    constexpr double z = -.003;
    for (double depth : {.000025, .000125, -.000005}) {
        const double r = shape.Radius - depth;
        const double y = std::sqrt((r*r-z*z)*(1.+1./1024));
        shape.Transform.Position = {0, y + shape.HalfHeight, z};
        for (Vector3d delta : {Vector3d{}, Vector3d{-.00171,0,-.0047}}) {
            std::vector<ShapeHit> hits;
            const bool found = f.Physics.CastShape(shape,delta,~0u,true,hits,f.Error);
            Check(f.Error.empty(),f.Error);
            if (depth > .0001) {
                Check(found && hits[0].InitialOverlap && std::abs(hits[0].PenetrationDepth-depth)<.00001,
                      "Shallow mesh penetration did not match the closest feature");
            } else if (delta == Vector3d{})
                Check(!found,"Sub-tolerance ridge contact became an overlap");
            else if (found)
                Check(!hits[0].InitialOverlap && hits[0].PenetrationDepth == 0 && hits[0].Normal.Y > .99f,
                      "Tiny ridge contact produced a false penetration or wall");
        }
    }
}

void RestingStack() {
    Fixture f;
    f.Floor();
    for (uint64_t i=0;i<5;++i) {
        BodySettings box;
        box.Key = 10+i;
        box.Motion = MotionType::Dynamic;
        box.Transform.Position.Y = .5 + 1.02*i;
        Shape shape;
        shape.Collider = box.Key;
        box.Shapes = {shape};
        Check(f.Physics.PutBody(box,f.Error),f.Error);
    }
    for (int i=0;i<480;++i)
        f.Step({},false);
    for (uint64_t i=0;i<5;++i) {
        BodyState body;
        Check(f.Physics.GetBodyState(10+i,body),"Lost stacked body");
        const auto p = body.Transform.Position;
        Check(!body.Active && std::abs(p.Y-(.5+i))<.035 && std::hypot(p.X,p.Z)<.05,
              "Stack did not settle or drifted");
    }
}

void CrossTiles() {
    Fixture f;
    MeshGeometry flat{{{-2,0,-2},{-2,0,0},{2,0,0},{2,0,-2}}, {0,1,2,0,2,3}};
    f.Surface(flat);
    f.Surface(flat,2,{0,.003,2});
    f.Capsule({-.25,0,-1},true);
    WorldPoint previous{-.25,0,-1};
    for (int i=0;i<60;++i) {
        const auto p = f.Step({.25f,0,2});
        Check(p.Z - previous.Z > .02 && p.Y > -.005 && p.Y < .015,
              "Moving capsule caught at a 3 mm tile seam");
        previous = p;
    }
    for (int i=0;i<100;++i)
        previous = f.Step({0,-1,2});
    Check(previous.Y < -.5, "Mesh support persisted after running off the edge");
}

void ReleaseFriction() {
    Fixture f;
    f.Floor();
    f.Capsule({},true,.195f);
    for (int i=0;i<68;++i)
        f.Step();
    WorldPoint stop{};
    for (int i=0;i<4;++i)
        stop=f.Step({.4f,0,0});
    Check(stop.X > .01, "Capsule never started sliding");
    double drift=0;
    for (int i=0;i<18;++i) {
        const auto p = f.Step();
        drift=std::max(drift,std::hypot(p.X-stop.X,p.Z-stop.Z));
    }
    std::cout<<"Flat stop drift "<<drift<<" m\n";
    Check(drift < .0001, "Prior friction anchor pulled a stopped body backwards");
}

void InclineFriction() {
    Fixture f;
    constexpr float angle = .15f;
    f.Floor({0,0,std::sin(angle/2),std::cos(angle/2)});
    f.Capsule({0,(1+Radius)/std::cos(angle)-1-Radius,0},false);
    auto start = f.Step();
    WorldPoint p{};
    for (int i=0;i<300;++i)
        p=f.Step({},false);
    std::cout<<"Incline drift "<<std::abs(p.X-start.X)<<" m\n";
    Check(std::abs(p.X-start.X) < .005,"Passive body drifted down a high-friction incline");
}
} // namespace

int main() {
    try {
        ReleaseFriction();
        InclineFriction();
        RidgeSupport(false);
        RidgeSupport(true);
        RidgeDepth();
        TouchingFace();
        CrossTiles();
        RestingStack();
        std::cout << "PASS mesh ridges, contacts, crossings and static friction\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}
