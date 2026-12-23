#include "TestBackend.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {
using namespace GPhysics;
constexpr float Dt = 1.f / 60;
constexpr uint64_t FirstMover = 10000;

void Check(bool ok, const std::string &message) {
    if (!ok)
        throw std::runtime_error(message);
}

struct Fixture {
    World Physics;
    std::vector<Contact> Events;
    std::string Error;
    Fixture() { Check(Physics.Initialize(Error, nullptr, TestBackend), Error); }
    void Put(const BodySettings &body) { Check(Physics.PutBody(body, Error), Error); }
    void Step() { Check(Physics.Step(Dt, Events, Error), Error); }
    BodyState State(uint64_t key) {
        BodyState state;
        Check(Physics.GetBodyState(key, state), "Missing body");
        return state;
    }
};

BodySettings Box(uint64_t key, WorldPoint position, Vector3 half) {
    BodySettings body;
    body.Key = key;
    body.Transform.Position = position;
    Shape shape;
    shape.Collider = key;
    shape.HalfExtents = half;
    shape.Surface.Friction = 0;
    body.Shapes.push_back(shape);
    return body;
}

BodySettings Capsule(uint64_t key, WorldPoint position) {
    auto body = Box(key, position, {});
    body.Motion = MotionType::Dynamic;
    body.AllowedDOFs = 7;
    body.LinearDamping = 0;
    body.AllowSleeping = false;
    auto &shape = body.Shapes.front();
    shape.Type = ShapeType::Capsule;
    shape.Radius = .25f;
    shape.HalfHeight = .5f;
    return body;
}

WorldPoint Center(unsigned region) {
    return {100000. + 64 * (region % 10), 0, -100000. + 64 * (region / 10)};
}

void Populate(Fixture &f, unsigned regions, unsigned count, unsigned extra, bool mixed = false) {
    for (unsigned r = 0; r < regions; ++r) {
        auto p = Center(r);
        p.Y = -.5;
        f.Put(Box(1 + r, p, {15,.5f,15}));
    }
    for (unsigned i = 0; i < extra; ++i) {
        auto p = Center(i % regions);
        p.X += 18 + i / regions % 8;
        p.Z += int(i / regions / 8 % 25) - 12;
        p.Y = .5 + i / regions / 200;
        f.Put(Box(1000 + i, p, {.4f,.5f,.4f}));
    }
    const auto width = unsigned(std::ceil(std::sqrt(double(count) / regions)));
    for (unsigned i = 0; i < count; ++i) {
        auto p = Center(i % regions);
        p.X += int(i / regions % width) - int(width / 2);
        p.Z += int(i / regions / width) - int(width / 2);
        p.Y = .75;
        auto body = Capsule(FirstMover + i, p);
        if (mixed && i)
            body.Motion = MotionType::Kinematic;
        f.Put(body);
    }
}

void CheckRegions() {
    Fixture f;
    constexpr unsigned regions = 16, count = 80;
    Populate(f, regions, count, 256);
    const auto checkStep = [&](Contact::Phase first, Contact::Phase rest, bool trigger = false) {
        f.Step();
        Check(f.Events.size() == count, "Lost or duplicate regional contacts");
        std::vector<bool> seen(count);
        for (const auto &c : f.Events) {
            const auto i = c.SecondCollider - FirstMover;
            Check(i < count && !seen[i] && c.FirstCollider == 1 + i % regions, "Wrong region or duplicate pair");
            seen[i] = true;
            const bool inFirst = i % regions == 0;
            Check(c.State == (inFirst ? first : rest) && c.Trigger == (trigger && inFirst),
                  "Unexpected contact phase or trigger");
        }
    };
    const auto probe = [&](bool solid, bool trigger = false) {
        const auto p = f.State(FirstMover).Transform.Position;
        RayHit hit;
        const std::vector<uint64_t> ignore{FirstMover};
        Check(f.Physics.Raycast(p, {0,-2,0}, ~0u, false, hit, ignore) == solid &&
              (!solid || hit.Collider == 1), "Stale floor ray");
        QueryShape query;
        query.Type = ShapeType::Sphere;
        query.Radius = .15f;
        query.Transform.Position = p;
        std::vector<ShapeHit> hits;
        Check(f.Physics.CastShape(query, {0,-2,0}, ~0u, true, hits, f.Error, ignore) == (solid || trigger) &&
              f.Error.empty() && (hits.empty() || (hits.size() == 1 && hits[0].Collider == 1)), "Stale shape cast");
        double fraction;
        Check(f.Physics.Sweep(FirstMover, {0,-1,0}, fraction, f.Error) &&
              (solid ? fraction < .02 : fraction == 1), "Stale body sweep");
    };
    using Phase = Contact::Phase;
    probe(true);
    checkStep(Phase::Enter, Phase::Enter);
    checkStep(Phase::Stay, Phase::Stay);
    auto p = Center(0);
    p.Y = -5;
    Check(f.Physics.SetPose(1, {p,{}}, false, 0), "Floor teleport failed");
    probe(false);
    checkStep(Phase::Exit, Phase::Stay);
    p.Y = -.5;
    auto sensor = Box(1, p, {15,.5f,15});
    sensor.Shapes.front().Trigger = true;
    f.Put(sensor);
    probe(false, true);
    checkStep(Phase::Enter, Phase::Stay, true);
    f.Physics.RemoveBody(1);
    probe(false);
    checkStep(Phase::Exit, Phase::Stay, true);
}

void CheckMovingRegion() {
    Fixture f;
    f.Physics.SetGravity({});
    auto carrier = Box(10, {0,0,0}, {1,.5f,1});
    carrier.Motion = MotionType::Kinematic;
    f.Put(carrier);
    auto probe = Capsule(20, {64,0,0});
    probe.Shapes[0].Trigger = true;
    f.Put(probe);
    for (unsigned step = 0; step < 90; ++step)
        f.Step();
    Check(f.Events.empty(), "Distant bodies made contact");
    if (TestBackend == PhysicsBackend::PhysX)
        Check(f.State(10).Active, "Idle kinematic unexpectedly inactive");
    const auto move = [&](double x) {
        Check(f.Physics.SetPose(10, {{x,0,0},{}}, true, Dt), "Move failed");
        f.Step();
        auto state = f.State(10);
        Check(state.Active && std::abs(state.Transform.Position.X - x) < .001, "Kinematic motion lost");
        RayHit hit;
        Check(f.Physics.Raycast({x,2,0}, {0,-4,0}, ~0u, true, hit, {20}) && hit.Collider == 10,
              "Moving shape not queryable");
    };
    for (int x = 1; x <= 64; ++x)
        move(x);
    Check(f.Events.size() == 1 && f.Events[0].Trigger && f.Events[0].State == Contact::Phase::Enter,
          "Missing discrete arrival contact");
    f.Step();
    Check(f.Events.size() == 1 && f.Events[0].Trigger && f.Events[0].State == Contact::Phase::Stay,
          "Kinematic body did not join dynamic region");
    f.Physics.RemoveBody(20);
    move(65);
    Check(f.Events.size() == 1 && f.Events[0].State == Contact::Phase::Exit, "Lost last dynamic exit");
    move(66);
    Check(f.Events.empty(), "Repeated dynamic exit");
    probe.Transform.Position.X = 66;
    f.Put(probe);
    f.Step();
    Check(f.Events.size() == 1 && f.Events[0].State == Contact::Phase::Enter, "Missing dynamic re-entry");
    RayHit hit;
    Check(f.Physics.Raycast({66,2,0}, {0,-4,0}, ~0u, true, hit, {10}) && hit.Collider == 20,
          "Replaced body not queryable");
    Check(f.Physics.SetPose(20, {{-40,0,0},{}}, false, 0), "Dynamic teleport failed");
    Check(!f.Physics.Raycast({66,2,0}, {0,-4,0}, ~0u, true, hit, {10}) &&
          f.Physics.Raycast({-40,2,0}, {0,-4,0}, ~0u, true, hit) && hit.Collider == 20,
          "Stale moving bounds before next step");
}

void CheckKinematicSensors() {
    using Phase = Contact::Phase;
    for (auto motion : {MotionType::Static, MotionType::Kinematic}) {
        for (bool movingSensor : {false, true}) {
            Fixture f;
            auto mover = Box(1, {0,0,0}, {1,1,1});
            mover.Motion = MotionType::Kinematic;
            mover.Shapes.front().Trigger = movingSensor;
            f.Put(mover);
            auto other = Box(2, {1,0,0}, {1,1,1});
            other.Motion = motion;
            other.Shapes.front().Trigger = !movingSensor;
            f.Put(other);
            const auto check = [&](Phase phase) {
                Check(f.Physics.SetVelocity(1, {.1f,0,0}, {}), "Kinematic movement rejected");
                f.Step();
                Check(f.Events.size() == 1 && f.Events[0].Trigger && f.Events[0].State == phase &&
                      f.Events[0].FirstCollider == 1 && f.Events[0].SecondCollider == 2,
                      "Lost or duplicate sensor event without a dynamic body");
            };
            check(Phase::Enter);
            check(Phase::Stay);
            Check(f.Physics.SetPose(1, {{64,0,0},{}}, false, 0), "Failed to leave sensor region");
            check(Phase::Exit);
            f.Step();
            Check(f.Events.empty(), "Repeated sensor exit");
            Check(f.Physics.SetPose(1, {{0,0,0},{}}, false, 0), "Failed to return to sensor region");
            check(Phase::Enter);
            f.Physics.RemoveBody(2);
            check(Phase::Exit);
        }
    }
}

void CheckSensorTarget() {
    Fixture f;
    auto sensor = Box(1, {}, {2,2,2});
    sensor.Shapes.front().Trigger = true;
    f.Put(sensor);
    auto mover = Box(2, {6,0,0}, {});
    mover.Motion = MotionType::Kinematic;
    mover.Shapes.front().Type = ShapeType::Sphere;
    f.Put(mover);

    using Phase = Contact::Phase;
    bool inside = false;
    unsigned enters = 0, stays = 0, exits = 0;
    const auto move = [&](double from, double to, unsigned steps) {
        Check(f.Physics.SetPose(2, {{to,0,0},{}}, true, Dt), "Sensor target rejected");
        for (unsigned n = 0; n < steps; ++n) {
            f.Step();
            const auto state = f.State(2);
            const double expected = n == 0 ? (to - from) / Dt : 0;
            Check(std::abs(state.Transform.Position.X - to) < .001 &&
                  std::abs(state.LinearVelocity.X - expected) < .001, "Lost sensor target or arrival speed");
            Check(f.Events.size() <= 1, "Duplicate sensor contact in one step");
            for (const auto &c : f.Events) {
                Check(c.Trigger && c.FirstCollider == 1 && c.SecondCollider == 2, "Unexpected target pair");
                Check(inside == (c.State != Phase::Enter), "Out-of-order target event");
                inside = c.State != Phase::Exit;
                enters += c.State == Phase::Enter;
                stays += c.State == Phase::Stay;
                exits += c.State == Phase::Exit;
            }
        }
    };
    move(6, 0, 4);
    Check(enters == 1 && stays > 0 && !exits, "Missing sensor target entry or persistence");
    move(0, 6, 3);
    Check(enters == 1 && exits == 1, "Missing sensor target exit");
    move(6, 0, 3);
    Check(enters == 2 && exits == 1, "Missing sensor target re-entry");
}

// Each pair overlaps within its own layer. All other layers and the
// triangle floor remain eligible for contact.
constexpr unsigned Tiles = 50;
constexpr unsigned Obstacles = 16;
constexpr unsigned Movers = 500;

BodySettings FilteredCapsule(unsigned i, WorldPoint p, unsigned layers) {
    auto body = Capsule(FirstMover + i, p);
    auto &s = body.Shapes.front();
    s.Layer = 1 + (i % Tiles + i / Tiles / 2) % layers;
    s.Mask = ~(1u << s.Layer);
    return body;
}

void Terrain(Fixture &f, unsigned layers, bool crossing) {
    MeshGeometry mesh;
    for (int z = -7; z <= 7; ++z)
        for (int x = -7; x <= 7; ++x)
            mesh.Vertices.push_back({4.f * x, 0, 4.f * z});
    for (unsigned z = 0; z < 14; ++z)
        for (unsigned x = 0; x < 14; ++x) {
            const auto a = 15 * z + x;
            mesh.Indices.insert(mesh.Indices.end(), {a,a+15,a+1,a+1,a+15,a+16});
        }
    for (unsigned r = 0; r < Tiles; ++r) {
        auto floor = Box(1 + r, Center(r), {});
        auto &s = floor.Shapes.front();
        s.Type = ShapeType::TriangleMesh;
        s.Mesh = &mesh;
        s.GeometryRevision = 1;
        f.Put(floor);
        for (unsigned j = 0; j < Obstacles; ++j) {
            auto p = Center(r);
            p.X += 6 * int(j / 2) - 21;
            p.Y = 1;
            p.Z += j % 2 ? 11 : -11;
            auto wall = Box(1000 + Obstacles * r + j, p, {.5f,1,.5f});
            wall.Shapes.front().Surface.Friction = .5f;
            f.Put(wall);
        }
    }
    for (unsigned i = 0; i < Movers; ++i) {
        const auto r = i % Tiles, row = i / Tiles;
        auto p = Center(r);
        // With 3 m/s at 60 Hz, a different group crosses a 32 m cell
        // boundary each step. The floor and total body count do not change.
        p.X += (crossing ? 14.775 : -5.025) - .05 * r;
        p.Z += 3 * int(row / 2) - 5.64 + .2 * (row % 2);
        p.Y = .75;
        f.Put(FilteredCapsule(i, p, layers));
    }
}

void CheckTerrain() {
    Fixture f;
    Terrain(f, 6, true);
    for (unsigned n = 0; n < 5; ++n) {
        for (unsigned i = 0; i < Movers; ++i)
            Check(f.Physics.SetVelocity(FirstMover+i, {3,0,0}, {}), "Capsule velocity rejected");
        f.Step();
        Check(f.Events.size() == Movers, "Incorrect terrain contact count");
        std::vector<bool> seen(Movers);
        for (const auto &c : f.Events) {
            auto i = c.SecondCollider - FirstMover;
            Check(i < Movers && !seen[i] && c.FirstCollider == 1 + i % Tiles &&
                  !c.Trigger && c.State == (n ? Contact::Phase::Stay : Contact::Phase::Enter),
                  "Filtered pair contacted or a terrain contact was lost");
            seen[i] = true;
        }
    }
    const auto before = f.State(FirstMover);
    Check(!f.Physics.Step(0, f.Events, f.Error) && !f.Error.empty() && f.Events.empty() &&
          f.State(FirstMover).Transform == before.Transform, "Invalid step advanced terrain");
    auto changed = FilteredCapsule(0, before.Transform.Position, 6);
    changed.Shapes.front().Layer = 31;
    changed.Shapes.front().Mask = ~0u;
    f.Put(changed);
    f.Step();
    const auto pair = [](const Contact &c) {
        return c.FirstCollider == FirstMover && c.SecondCollider == FirstMover + Tiles;
    };
    auto it = std::find_if(f.Events.begin(), f.Events.end(), pair);
    Check(it != f.Events.end() && it->State == Contact::Phase::Enter && !it->Trigger,
          "Unmasked capsule pair failed to enter");
    f.Physics.RemoveBody(FirstMover);
    f.Step();
    it = std::find_if(f.Events.begin(), f.Events.end(), pair);
    Check(it != f.Events.end() && it->State == Contact::Phase::Exit, "Removed capsule pair lost its exit");
    auto p = Center(0);
    p.X -= 21;
    p.Y = 1;
    p.Z += 8;
    RayHit hit;
    Check(f.Physics.Raycast(p, {0,0,6}, 1, false, hit) && hit.Collider == 1001,
          "Static obstacle missing from terrain query");
}

// Identical coefficients with different combine modes must stay distinct.
// Replacing and removing one owner must leave other shapes unchanged.
void CheckSharedSurfaces() {
    Fixture f;
    f.Put(Box(1, {0,-.5,0}, {8,.5f,8}));
    auto make = [](unsigned i, CombineMode mode) {
        auto body = Capsule(10+i, {double(i)-2,.8,0});
        auto &surface = body.Shapes.front().Surface;
        surface.Restitution = 1;
        surface.RestitutionCombine = mode;
        body.LinearVelocity = {0,-6,0};
        return body;
    };
    for (unsigned round = 0; round != 2; ++round) {
        for (unsigned i = 0; i < 4; ++i)
            f.Put(make(i, CombineMode::Maximum));
        f.Put(make(1, CombineMode::Minimum));
        auto invalid = make(2, CombineMode::Minimum);
        invalid.Shapes.front().Surface.Restitution = 2;
        Check(!f.Physics.PutBody(invalid, f.Error) && !f.Error.empty(),
              "Invalid replacement material accepted");
        // The first leaf is valid and uses a new surface. Failure while
        // cooking the second leaf must also discard that partial registration.
        invalid.Shapes.front().Surface.Restitution = .25f;
        MeshGeometry badHull{{{0,0,0},{1,0,0},{0,1,0},{0,0,1}}, {0,1,99}};
        Shape bad;
        bad.Collider = 20;
        bad.Type = ShapeType::ConvexHull;
        bad.Mesh = &badHull;
        bad.GeometryRevision = 1;
        invalid.Shapes.push_back(bad);
        Check(!f.Physics.PutBody(invalid, f.Error) && !f.Error.empty(),
              "Invalid compound replacement accepted");
        f.Physics.RemoveBody(13);
        for (unsigned i = 0; i < 8; ++i)
            f.Step();
        const auto a = f.State(10), b = f.State(11), c = f.State(12);
        Check(a.LinearVelocity.Y > 3 && c.LinearVelocity.Y > 3 && std::abs(b.LinearVelocity.Y) < .2,
              "Restitution combine or material lifetime changed");
        for (unsigned i = 0; i < 3; ++i)
            f.Physics.RemoveBody(10+i);
        f.Step();
    }
}

void CheckContactHistory() {
    Fixture f;
    auto floor = Box(1, {0,-.5,0}, {5,.5f,5});
    f.Put(floor);
    f.Put(Capsule(2, {0,.75,0}));
    f.Step();
    f.Step();
    using Phase = Contact::Phase;
    Check(f.Events.size() == 1 && f.Events.front().State == Phase::Stay &&
          !f.Events.front().Points.empty(), "Missing persistent ground contact");
    const auto last = f.Events.front();
    f.Events.front().Points.clear();
    floor.Shapes.front().Trigger = true;
    f.Put(floor);
    f.Step();
    Check(f.Events.size() == 2 && f.Events[0].State == Phase::Exit && !f.Events[0].Trigger &&
          f.Events[0].Points == last.Points && f.Events[0].Normal == last.Normal &&
          f.Events[1].State == Phase::Enter && f.Events[1].Trigger, "Contact type change lost exit or enter");
    const auto trigger = f.Events[1];
    f.Physics.RemoveBody(2);
    f.Step();
    Check(f.Events.size() == 1 && f.Events[0].State == Phase::Exit && f.Events[0].Trigger &&
          f.Events[0].Points == trigger.Points, "Removed region lost its last contact");
    f.Step();
    Check(f.Events.empty(), "Removed region reported a second exit");
}

using Clock = std::chrono::steady_clock;
double Ms(Clock::time_point begin) {
    return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

enum class Layout { Dynamic, Mixed, Terrain, Crossing, Replacing };

void Benchmark(unsigned regions, unsigned extra, Layout layout = Layout::Dynamic, unsigned layers = 0) {
    constexpr unsigned count = Movers, steps = 120, warm = 12;
    const bool mixed = layout == Layout::Mixed;
    const float speed = layers ? 3.f : .2f;
    Fixture f;
    auto start = Clock::now();
    if (layers)
        Terrain(f, layers, layout == Layout::Crossing);
    else
        Populate(f, regions, count, extra, mixed);
    const auto setup = Ms(start);
    std::vector<double> samples;
    std::vector<WorldPoint> positions(count);
    std::vector<WorldPoint> initial(count);
    for (unsigned i = 0; i < count; ++i)
        initial[i] = f.State(FirstMover + i).Transform.Position;
    double write = 0, read = 0, cold = 0, total = 0;
    unsigned contacts = 0;
    for (unsigned n = 0; n < warm + steps; ++n) {
        start = Clock::now();
        if (layout == Layout::Replacing) {
            const auto i = n % count;
            f.Put(FilteredCapsule(i, n ? positions[i] : initial[i], layers));
        }
        for (unsigned i = 0; i < count; ++i)
            Check(f.Physics.SetVelocity(FirstMover+i, {speed,0,0}, {}), "Drive rejected");
        if (n >= warm) write += Ms(start);
        start = Clock::now();
        f.Step();
        const double elapsed = Ms(start);
        if (!n) cold = elapsed;
        if (n >= warm) {
            total += elapsed;
            samples.push_back(elapsed);
            contacts += unsigned(f.Events.size());
            if (layers)
                for (const auto &c : f.Events)
                    Check(c.SecondCollider >= FirstMover && c.FirstCollider == 1 + (c.SecondCollider - FirstMover) % regions &&
                          c.State == Contact::Phase::Stay && !c.Trigger, "Unexpected terrain contact");
        }
        start = Clock::now();
        for (unsigned i = 0; i < count; ++i)
            positions[i] = f.State(FirstMover+i).Transform.Position;
        if (n >= warm) read += Ms(start);
    }
    Check(contacts == steps * (mixed ? 1 : count), "Unexpected contact count");
    double drift = 0;
    for (unsigned i = 0; i < count; ++i) {
        const auto p = positions[i];
        const auto dx = p.X - initial[i].X - double(speed) * (warm + steps) * Dt;
        const auto dz = p.Z - initial[i].Z;
        drift = std::max({drift, std::abs(dx), std::abs(dz)});
        // Unlike a single flat box, tessellated terrain also produces
        // contacts with interior edges along the 6.6 m path.
        const double limit = layers ? .01 : .001;
        if (!(std::abs(p.Y - .75) < .02 && std::abs(dx) < limit && std::abs(dz) < limit))
            throw std::runtime_error("Unexpected final position " + std::to_string(i) + ", dx " +
                std::to_string(dx) + ", y " + std::to_string(p.Y) + ", dz " + std::to_string(dz));
    }
    std::sort(samples.begin(), samples.end());
    std::cout << std::fixed << std::setprecision(4) << "regions=" << regions << " extra=" << extra
              << " dynamic=" << (mixed ? 1 : count) << " layers=" << layers
              << " crossing=" << (layout == Layout::Crossing) << " replacing=" << (layout == Layout::Replacing)
              << " setup=" << setup << " cold=" << cold << " p50=" << samples[steps/2]
              << " p95=" << samples[steps*95/100] << " mean=" << total/steps
              << " write=" << write/steps << " read=" << read/steps
              << " events=" << contacts << " drift=" << drift;
    constexpr unsigned queries = 128;
    const auto mask = layers ? 1u : ~0u;
    std::vector<ShapeHit> hits;
    std::vector<uint64_t> ignored(1);
    for (int type = 0; type < 3; ++type) {
        start = Clock::now();
        for (unsigned i = 0; i < queries; ++i) {
            const unsigned j = i * 37 % count;
            const auto p = positions[j];
            const auto floor = 1 + j % regions;
            ignored[0] = FirstMover + j;
            if (type == 0) {
                RayHit hit;
                if (!f.Physics.Raycast(p, {0,-2,0}, mask, false, hit, ignored) || hit.Collider != floor)
                    throw std::runtime_error("Ray miss, collider " + std::to_string(hit.Collider) +
                        ", expected " + std::to_string(floor) + ", at " + std::to_string(p.X) + ", " + std::to_string(p.Z));
            } else if (type == 1) {
                QueryShape sphere;
                sphere.Type = ShapeType::Sphere;
                sphere.Radius = .15f;
                sphere.Transform.Position = p;
                Check(f.Physics.CastShape(sphere, {0,-2,0}, mask, false, hits, f.Error, ignored) &&
                      hits.size() == 1 && hits[0].Collider == floor, "Cast miss");
            } else {
                double fraction;
                Check(f.Physics.Sweep(FirstMover+j, {0,-1,0}, fraction, f.Error) && fraction < .02, "Sweep miss");
            }
        }
        std::cout << (type == 0 ? " rays=" : type == 1 ? " casts=" : " sweeps=") << Ms(start);
    }
    std::cout << '\n';
}
} // namespace

int main(int argc, char **argv) {
    try {
        if (argc == 2 && std::string_view(argv[1]) == "--benchmark") {
            for (auto regions : {1u, 25u, 100u}) {
                for (auto extra : {0u, 500u, 4000u})
                    Benchmark(regions, extra);
                Benchmark(regions, 0, Layout::Mixed);
            }
        } else if (argc == 2 && std::string_view(argv[1]) == "--terrain") {
            for (auto layout : {Layout::Terrain, Layout::Crossing, Layout::Replacing})
                for (unsigned layers : {1u, 6u})
                    Benchmark(Tiles, Tiles * Obstacles, layout, layers);
        } else {
            CheckTerrain();
            CheckSharedSurfaces();
            CheckContactHistory();
            CheckRegions();
            CheckMovingRegion();
            CheckKinematicSensors();
            CheckSensorTarget();
        }
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
