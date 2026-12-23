#pragma once
#include "PxWorld.h"
#include <array>

namespace GPhysics::Detail {
using Pair = std::pair<uint64_t, uint64_t>;
enum ShapeFlags : uint32_t { Dynamic = 1, Sensor = 2, Continuous = 4 };
struct Region;
struct StaticTree;
using Origin = std::array<double, 3>;

struct Simulation {
    struct ContactHistory {
        Contact Last;
        // Only a solid/trigger transition needs two values in the same step.
        std::unique_ptr<Contact> Replaced;
        bool Present = false, Changed = false;
    };
    physx::PxPhysics &SDK;
    std::map<Origin, std::unique_ptr<Region>> Regions;
    std::unique_ptr<StaticTree> Fixed;
    std::vector<PxBody *> Movers;
    bool MoversDirty = true;
    std::map<Pair, ContactHistory> History;

    explicit Simulation(physx::PxPhysics &);
    ~Simulation();
    Region *EnsureRegion(Origin, std::string &);
    void InvalidateBodies(MotionType);
    bool RefreshBodies(PxWorld &, float, std::string &);
    void Forget(PxBody &);
    void PublishContacts(std::vector<Contact> &);
    bool Step(PxWorld &, float, std::vector<Contact> &, std::string &);
};
}
