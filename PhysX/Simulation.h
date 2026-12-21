#pragma once
#include "PxWorld.h"
#include <array>
#include <set>

namespace GPhysics::Detail {
using Pair = std::pair<uint64_t, uint64_t>;
enum ShapeFlags : uint32_t { Dynamic = 1, Sensor = 2, Continuous = 4 };
struct Region;
using Origin = std::array<double, 3>;

struct Simulation {
    physx::PxPhysics &SDK;
    std::map<Origin, std::unique_ptr<Region>> Regions;
    std::map<Pair, Contact> Active, Previous;
    std::set<Pair> Changed;

    explicit Simulation(physx::PxPhysics &);
    ~Simulation();
    Region *EnsureRegion(Origin, std::string &);
    void Forget(PxBody &);
    bool Step(PxWorld &, float, std::vector<Contact> &, std::string &);
};
}
