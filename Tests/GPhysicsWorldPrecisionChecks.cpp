#include "TestBackend.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace {
using namespace GPhysics;
constexpr float StepTime = 1.f / 60;
constexpr double PointTolerance = 0.0001; // Metres.
constexpr double LandingTolerance = 0.002;

static_assert(std::is_same_v<decltype(BodyState{}.Transform.Position), WorldPoint>);
static_assert(std::is_same_v<decltype(Shape{}.LocalPose.Position), Vector3>);
static_assert(std::is_same_v<decltype(Contact{}.Points)::value_type, WorldPoint>);
static_assert(std::is_same_v<decltype(RayHit{}.Position), WorldPoint>);
static_assert(std::is_same_v<decltype(WorldPoint{}.X), double>);
static_assert(std::is_same_v<decltype(RayHit{}.Distance), double>);
static_assert(std::is_same_v<decltype(RayHit{}.Fraction), double>);

void Check(bool ok, const std::string& message) {
    if (!ok)
        throw std::runtime_error(message);
}

void Near(double actual, double expected, double tolerance, const char* measurement) {
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::ostringstream detail;
        detail << std::setprecision(15) << measurement << " measured " << actual
               << ", expected " << expected << " +/- " << tolerance;
        throw std::runtime_error(detail.str());
    }
}

WorldPoint Offset(WorldPoint origin, double x, double y, double z) {
    return {origin.X + x, origin.Y + y, origin.Z + z};
}

double Distance(WorldPoint a, WorldPoint b) {
    return std::hypot(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
}

struct Fixture {
    World world;
    std::string error;
    std::vector<Contact> events;

    Fixture() {
        Check(world.Initialize(error, nullptr, TestBackend), error);
        world.SetGravity({});
    }
    void Put(const BodySettings& body) { Check(world.PutBody(body, error), error); }
    void Step() { Check(world.Step(StepTime, events, error), error); }
    BodyState State(uint64_t key) const {
        BodyState state;
        Check(world.GetBodyState(key, state), "Body state missing");
        return state;
    }
};

BodySettings Body(uint64_t key, MotionType motion, WorldPoint at) {
    BodySettings body;
    body.Key = key;
    body.Motion = motion;
    body.Transform.Position = at;
    body.LinearDamping = 0;
    Shape shape;
    shape.Collider = key;
    body.Shapes = {shape};
    return body;
}

void CheckMotion(WorldPoint origin) {
    Fixture fixture;
    const auto start = Offset(origin, 0.1255, -0.2495, 0.3755);
    auto dynamic = Body(1, MotionType::Dynamic, start);
    dynamic.AllowSleeping = false;
    fixture.Put(dynamic);
    const double creationError = Distance(fixture.State(1).Transform.Position, start);
    auto pose = dynamic.Transform;
    pose.Position = Offset(start, 0.0005, -0.0005, 0.0005);
    Check(fixture.world.SetPose(1, pose, false, StepTime), "Dynamic SetPose failed");
    const auto positionBeforeFailure = fixture.State(1).Transform.Position;
    const double teleportError = Distance(positionBeforeFailure, pose.Position);

    const auto checkPreservedBody = [&](const std::string& operation) {
        Check(fixture.State(dynamic.Key).Transform.Position == positionBeforeFailure,
              operation + " changed the body's position");
        RayHit hit;
        const auto rayOrigin = Offset(pose.Position, 0, 1.5, 0);
        Check(fixture.world.Raycast(rayOrigin, {0, -2, 0}, ~0u, false, hit) &&
                  hit.Collider == dynamic.Shapes.front().Collider,
              operation + " lost the original collider");
        Near(hit.Distance, 1, PointTolerance, "Preserved box ray distance");
        Near(Distance(hit.Position, Offset(pose.Position, 0, 0.5, 0)), 0, PointTolerance,
             "Preserved box ray position");
    };
    auto replacement = dynamic;
    replacement.Shapes.front().Collider = 99;
    replacement.Transform.Position.X = std::numeric_limits<double>::infinity();
    Check(!fixture.world.PutBody(replacement, fixture.error) && !fixture.error.empty(),
          "Non-finite replacement position was accepted or returned no error");
    checkPreservedBody("Rejected PutBody");
    auto invalidPose = pose;
    invalidPose.Position.Z = std::numeric_limits<double>::quiet_NaN();
    Check(!fixture.world.SetPose(dynamic.Key, invalidPose, false, StepTime),
          "Non-finite SetPose position was accepted");
    checkPreservedBody("Rejected SetPose");

    // Each endpoint is about half a millimetre farther along each axis. Compute it from
    // the submitted velocity and fixed time, independently of previous solver output.
    const Vector3 velocity{0.03f, -0.03f, 0.03f};
    Check(fixture.world.SetVelocity(1, velocity, {}), "Dynamic SetVelocity failed");
    double dynamicError = 0;
    for (unsigned frame = 1; frame <= 20; ++frame) {
        fixture.Step();
        const double time = static_cast<double>(StepTime) * frame;
        const auto expected = Offset(pose.Position, velocity.X * time, velocity.Y * time, velocity.Z * time);
        const double error = Distance(fixture.State(1).Transform.Position, expected);
        Near(error, 0, PointTolerance, "Dynamic endpoint error");
        dynamicError = std::max(dynamicError, error);
    }

    auto kinematic = Body(2, MotionType::Kinematic, Offset(start, 3, 4, 5));
    fixture.Put(kinematic);
    auto target = kinematic.Transform;
    target.Position = Offset(target.Position, -0.0005, 0.0005, 0.0005);
    Check(fixture.world.SetPose(2, target, true, StepTime), "Kinematic target rejected");
    fixture.Step();
    const double kinematicError = Distance(fixture.State(2).Transform.Position, target.Position);
    std::cout << "  motion error (m): creation " << creationError << ", teleport " << teleportError
              << ", dynamic endpoints max " << dynamicError << ", kinematic " << kinematicError << '\n';
    Near(creationError, 0, PointTolerance, "Created dynamic position error");
    Near(teleportError, 0, PointTolerance, "Half-millimetre teleport error");
    Near(kinematicError, 0, PointTolerance, "Kinematic endpoint error");
}

void CheckKinematicTargets() {
    Fixture fixture;
    const WorldPoint start{100000.0004, 2, -3};
    const auto body = Body(1, MotionType::Kinematic, start);
    fixture.Put(body);

    // One unit of travel is one step at 1 m/s along X and 1.5 rad/s about Y.
    const auto pose = [&](float units) -> WorldPose {
        const float halfAngle = .75f * units * StepTime;
        return {Offset(start, units * StepTime, 0, 0), {0, std::sin(halfAngle), 0, std::cos(halfAngle)}};
    };
    const auto target = [&](float units, float steps) {
        Check(fixture.world.SetPose(1, pose(units), true, steps * StepTime), "Kinematic target rejected");
    };
    const auto step = [&] {
        fixture.Step();
        return fixture.State(1);
    };
    const auto verify = [&](const BodyState& state, float units, float speed) {
        const auto expected = pose(units);
        const auto& q = state.Transform.Rotation;
        const auto v = state.LinearVelocity, w = state.AngularVelocity;
        const float sign = q.W < 0 ? -1.f : 1.f;
        Near(Distance(state.Transform.Position, expected.Position), 0, 1.e-6, "Kinematic position error");
        Near(std::hypot(q.X, sign * q.Y - expected.Rotation.Y, q.Z), 0, 1.e-5, "Kinematic rotation error");
        Near(sign * q.W, expected.Rotation.W, 1.e-5, "Kinematic rotation W");
        Near(std::hypot(v.X - speed, v.Y, v.Z), 0, 1.e-5, "Kinematic linear velocity error");
        Near(std::hypot(w.X, w.Y - 1.5f * speed, w.Z), 0, .001, "Kinematic angular velocity error");
        if (!speed)
            Check(v == Vector3{} && w == Vector3{}, "Idle kinematic velocity was not zero");
    };

    target(1, 1);
    const auto arrival = step();
    const auto idle = step();
    std::cout << "Kinematic arrival vx/wy " << arrival.LinearVelocity.X << '/' << arrival.AngularVelocity.Y
              << ", idle " << idle.LinearVelocity.X << '/' << idle.AngularVelocity.Y
              << ", drift (m) " << idle.Transform.Position.X - arrival.Transform.Position.X << '\n';
    verify(arrival, 1, 1);
    verify(idle, 1, 0);

    // The final partial interval covers only the remaining displacement.
    fixture.Put(body);
    target(1.5f, 1.5f);
    verify(step(), 1, 1);
    const auto terminal = step();
    std::cout << "Kinematic partial arrival vx/wy " << terminal.LinearVelocity.X << '/'
              << terminal.AngularVelocity.Y << ", travel (m) " << terminal.Transform.Position.X - start.X << '\n';
    verify(terminal, 1.5f, .5f);
    verify(step(), 1.5f, 0);

    // Reverse immediately on arrival, then replace the completed command with
    // a persistent velocity. Only an explicit stop should end that velocity.
    fixture.Put(body);
    target(1, 1);
    verify(step(), 1, 1);
    target(3, 2);
    verify(step(), 2, 1);
    verify(step(), 3, 1);
    target(2, 1);
    verify(step(), 2, -1);
    Check(fixture.world.SetVelocity(1, {-1, 0, 0}, {0, -1.5f, 0}), "Kinematic drive rejected");
    verify(step(), 1, -1);
    verify(step(), 0, -1);
    Check(fixture.world.SetVelocity(1, {}, {}), "Kinematic stop rejected");
    verify(step(), 0, 0);

    target(2, 2);
    verify(step(), 1, 1);
    Check(fixture.world.SetVelocity(1, {}, {}), "Cancellation rejected");
    verify(step(), 1, 0);

    // A teleport ends target motion. Reusing the key must not cancel the
    // replacement's explicit velocity, even across another teleport.
    target(2, 1);
    verify(step(), 2, 1);
    Check(fixture.world.SetPose(1, pose(0), false, 0), "Kinematic teleport rejected");
    verify(step(), 0, 0);
    target(1, 1);
    verify(step(), 1, 1);
    auto replacement = body;
    replacement.LinearVelocity = {1, 0, 0};
    replacement.AngularVelocity = {0, 1.5f, 0};
    fixture.Put(replacement);
    verify(step(), 1, 1);
    Check(fixture.world.SetPose(1, pose(2), false, 0), "Driven teleport rejected");
    verify(step(), 3, 1);

    // A one-second target must not leak a residual drive into step 61.
    fixture.Put(body);
    target(60, 60);
    for (unsigned i = 0; i < 59; ++i) fixture.Step();
    verify(step(), 60, 1);
    verify(step(), 60, 0);
}

void CheckCompound(WorldPoint origin) {
    Fixture fixture;
    const auto anchor = Offset(origin, -0.1255, 0.2495, -0.3755);
    auto compound = Body(10, MotionType::Static, anchor);
    compound.Shapes[0].HalfExtents = {0.25f, 0.125f, 0.375f};
    compound.Shapes[0].LocalPose.Position = {-1.75f, -0.25f, 1.5f};
    Shape second = compound.Shapes.front();
    second.Collider = 11;
    second.LocalPose.Position = {5.125f, 1.375f, -2.25f};
    compound.Shapes.push_back(second);
    fixture.Put(compound);
    double maxError = 0;
    for (const auto& leaf : compound.Shapes) {
        const auto local = leaf.LocalPose.Position;
        const auto surface = Offset(anchor, local.X, static_cast<double>(local.Y) + leaf.HalfExtents.Y, local.Z);
        const auto from = Offset(surface, 0, 1.1255, 0);
        RayHit hit;
        Check(fixture.world.Raycast(from, {0, -2, 0}, ~0u, false, hit) && hit.Collider == leaf.Collider,
              "Short ray missed the expected off-centre compound leaf");
        const double error = Distance(hit.Position, surface);
        Near(error, 0, PointTolerance, "Compound ray world point error");
        Near(hit.Distance, 1.1255, PointTolerance, "Compound ray distance");
        Near(hit.Fraction * 2, 1.1255, PointTolerance, "Compound ray fraction in metres");
        maxError = std::max(maxError, error);
    }
    std::cout << "  compound short-ray max point error (m): " << maxError << '\n';
}

struct Landing {
    double height = 0, penetration = 0;
};

Landing DropCapsule(WorldPoint origin) {
    Fixture fixture;
    fixture.world.SetGravity({0, -9.81f, 0});
    const auto surface = Offset(origin, 0.1255, -0.2495, 0.3755);
    auto floor = Body(1, MotionType::Static, Offset(surface, 0, -1, 0));
    floor.Shapes.front().HalfExtents = {6, 1, 6};
    fixture.Put(floor);
    auto capsule = Body(2, MotionType::Dynamic, Offset(surface, 0, 100, 0));
    auto& shape = capsule.Shapes.front();
    shape.Type = ShapeType::Capsule;
    shape.Radius = 0.25f;
    shape.HalfHeight = 0.5f;
    capsule.AllowedDOFs = 7; // Leave translation free and keep the capsule upright.
    fixture.Put(capsule);
    const double extent = static_cast<double>(shape.HalfHeight) + shape.Radius;
    double peakPenetration = 0;
    unsigned enters = 0, exits = 0;
    Landing rest;
    for (unsigned frame = 1; frame <= 600; ++frame) {
        fixture.Step();
        for (const auto& event : fixture.events) {
            Check(!event.Trigger && event.FirstCollider == 1 && event.SecondCollider == 2,
                  "Unexpected landing contact");
            enters += event.State == Contact::Phase::Enter;
            exits += event.State == Contact::Phase::Exit;
        }
        const auto state = fixture.State(2);
        const double height = state.Transform.Position.Y - surface.Y;
        const double penetration = std::max(0.0, extent - height);
        peakPenetration = std::max(peakPenetration, penetration);
        if (frame >= 541) {
            Check(!state.Active && std::abs(state.LinearVelocity.Y) < 1e-5, "Capsule did not settle/sleep");
            if (frame == 541)
                rest = {height, penetration};
            Near(height, rest.height, PointTolerance, "Sleeping capsule height variation");
        }
    }
    // Absolute geometry guards against tunnelling at every offset alike; the solver allows resting slop.
    Near(rest.height, extent, 0.025, "Resting height vs capsule geometry");
    Check(enters >= 1 && enters == exits + 1, "Sleeping capsule lost its floor contact");
    Check(fixture.world.AddForce(2, {0, 3, 0}, true), "Wake impulse rejected");
    fixture.Step();
    const auto awake = fixture.State(2);
    const double rise = (awake.Transform.Position.Y - surface.Y) - rest.height;
    Check(awake.Active && rise > 0.02 && awake.LinearVelocity.Y > 2, "Impulse failed to wake and move capsule");
    std::cout << "  100 m drop, 600 steps (m): rest height " << rest.height
              << ", rest penetration " << rest.penetration << ", peak penetration " << peakPenetration
              << ", wake rise " << rise << ", collision Enter/Exit " << enters << '/' << exits << '\n';
    return rest;
}

void CheckContactPoints(WorldPoint origin, bool isTrigger) {
    Fixture fixture;
    const auto anchor = Offset(origin, -0.1255, 0.2495, -0.3755);
    auto fixed = Body(1, MotionType::Static, anchor);
    fixed.Shapes.front().Type = ShapeType::Sphere;
    fixed.Shapes.front().Radius = 0.5f;
    fixed.Shapes.front().Trigger = isTrigger;
    fixture.Put(fixed);
    auto probe = Body(2, MotionType::Dynamic, Offset(anchor, 0, 2, 0));
    probe.Shapes.front().Type = ShapeType::Sphere;
    probe.Shapes.front().Radius = 0.25f;
    fixture.Put(probe);
    fixture.Step();
    Check(fixture.events.empty(), "Disjoint spheres generated a contact");
    auto inside = probe.Transform;
    inside.Position = Offset(anchor, 0, 0.74, 0);
    Check(fixture.world.SetPose(2, inside, false, StepTime), "Could not overlap probe with fixed sphere");
    const auto surfaceA = Offset(anchor, 0, 0.5, 0);
    const auto surfaceB = Offset(inside.Position, 0, -0.25, 0);
    unsigned enters = 0, exits = 0, points = 0;
    double maxError = 0;
    for (unsigned frame = 0; frame < 6; ++frame) {
        if (frame == 3)
            Check(fixture.world.SetPose(2, probe.Transform, false, StepTime), "Could not separate sphere pair");
        fixture.Step();
        for (const auto& event : fixture.events) {
            Check(event.Trigger == isTrigger && event.FirstCollider == 1 && event.SecondCollider == 2,
                  "Wrong sphere contact pair");
            if (event.State == Contact::Phase::Enter) {
                Check(frame < 3, "Late sphere Enter");
                ++enters;
                for (WorldPoint point : event.Points) {
                    // Either sphere may be the manifold's first body.
                    const double error = std::min(Distance(point, surfaceA), Distance(point, surfaceB));
                    Near(error, 0, PointTolerance, "Sphere contact world point error");
                    maxError = std::max(maxError, error);
                    ++points;
                }
            } else if (event.State == Contact::Phase::Exit) {
                Check(frame >= 3, "Premature sphere Exit");
                ++exits;
            }
        }
    }
    Check(enters == 1 && exits == 1 && points > 0, "Sphere Enter/Exit or contact points missing");
    std::cout << (isTrigger ? "  trigger" : "  collision") << " Enter/Exit " << enters << '/' << exits
              << ", contact points " << points << ", max point error (m) " << maxError << '\n';
}

void CheckCcd(WorldPoint origin) {
    Fixture fixture;
    const auto centre = Offset(origin, 0.1255, -0.2495, 0.3755);
    auto wall = Body(1, MotionType::Static, centre);
    wall.Shapes.front().HalfExtents = {0.025f, 2, 2};
    fixture.Put(wall);
    auto projectile = Body(2, MotionType::Dynamic, Offset(centre, -2, 0, 0));
    projectile.Shapes.front().Type = ShapeType::Sphere;
    projectile.Shapes.front().Radius = 0.1f;
    projectile.LinearVelocity = {240, 0, 0}; // Unobstructed travel is four metres in one step.
    projectile.Continuous = true;
    fixture.Put(projectile);
    double endpoint = 0;
    for (int i = 0; i < 5; ++i) {
        fixture.Step();
        endpoint = fixture.State(2).Transform.Position.X - centre.X;
        Check(endpoint > -0.25 && endpoint < -0.025, "CCD failed to stop the projectile on the wall's near side");
    }
    std::cout << "  CCD projectile centre relative to 50 mm wall (m): " << endpoint << '\n';
}
void SimultaneousIslands() {
    Fixture fixture;
    // One static sensor spans both islands. The centres of the movers run
    // across a local origin boundary during the same 0.5 mm/step motion.
    auto sensor = Body(1, MotionType::Static, {50016, 0, 0});
    sensor.Shapes[0].HalfExtents = {50002, 0.25f, 2};
    sensor.Shapes[0].Trigger = true;
    fixture.Put(sensor);
    constexpr double start = 15.9955;
    for (unsigned island = 0; island < 2; ++island) {
        auto mover = Body(2 + island, MotionType::Dynamic, {100000.0 * island + start, .49, 0});
        mover.Shapes[0].Type = ShapeType::Sphere;
        mover.Shapes[0].Radius = 0.25f;
        mover.LinearVelocity = {.03f, 0, 0};
        mover.AllowSleeping = false;
        fixture.Put(mover);
    }
    double maximum = 0;
    for (unsigned frame = 0; frame < 24; ++frame) {
        fixture.Step();
        Check(fixture.events.size() == 2, "Lost one of two distant active contacts");
        for (unsigned island = 0; island < 2; ++island) {
            const auto &contact = fixture.events[island];
            const double x = 100000.0 * island + start + (frame + 1) * double(.03f) * StepTime;
            const auto actual = fixture.State(2 + island);
            const double error = Distance(actual.Transform.Position, {x, .49, 0});
            maximum = std::max(maximum, error);
            Near(error, 0, PointTolerance, "Simultaneous migration position");
            Check(actual.Active && contact.FirstCollider == 1 && contact.SecondCollider == 2 + island &&
                  contact.Trigger && !contact.Points.empty() && contact.Normal.Y > .99f &&
                  contact.State == (frame ? Contact::Phase::Stay : Contact::Phase::Enter),
                  "Migration interrupted an active trigger or reversed its normal");
            Near(contact.Points[0].X, x - double(.03f) * StepTime, PointTolerance, "Migration contact point");
        }
    }
    RayHit ray;
    Check(fixture.world.Raycast({0, .49, 0}, {100020, 0, 0}, ~0u, false, ray, {2}) && ray.Collider == 3,
          "Remote ray did not see migrated body");
    Near(ray.Position.X, fixture.State(3).Transform.Position.X - .25, .01, "Remote ray at 100 km");
    fixture.world.RemoveBody(1);
    fixture.Step();
    Check(fixture.events.size() == 2 && fixture.events[0].State == Contact::Phase::Exit &&
          fixture.events[1].State == Contact::Phase::Exit, "Shared sensor removal did not terminate both contacts");
    fixture.Step();
    Check(fixture.events.empty(), "Repeated sensor exits after migration");
    std::cout << "Simultaneous islands and migration, maximum position error (m) " << maximum << '\n';
}
} // namespace

int main() {
    constexpr std::array<WorldPoint, 7> offsets{{
        {}, {10000, 0, 0}, {100000, 0, 0}, {-10000, 0, 0}, {-100000, 0, 0},
        {10000, -10000, 10000}, {-100000, 100000, -100000}
    }};
    try {
        std::cout << std::setprecision(12);
        CheckKinematicTargets();
        SimultaneousIslands();
        Landing baseline;
        for (std::size_t i = 0; i < offsets.size(); ++i) {
            const auto origin = offsets[i];
            std::cout << "World offset (m): (" << origin.X << ", " << origin.Y << ", " << origin.Z << ")\n";
            CheckMotion(origin);
            CheckCompound(origin);
            CheckContactPoints(origin, false);
            CheckContactPoints(origin, true);
            CheckCcd(origin);
            const auto rest = DropCapsule(origin);
            if (i == 0)
                baseline = rest;
            std::cout << "  vs origin (m): height delta " << rest.height - baseline.height
                      << ", penetration delta " << rest.penetration - baseline.penetration << '\n';
            Near(rest.height, baseline.height, LandingTolerance, "Resting height vs origin");
            Near(rest.penetration, baseline.penetration, LandingTolerance, "Resting penetration vs origin");
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}
