#pragma once
#include "GPhysics.h"

#if GPHYSICS_TEST_JOLT
inline constexpr auto TestBackend = GPhysics::PhysicsBackend::Jolt;
#else
inline constexpr auto TestBackend = GPhysics::PhysicsBackend::PhysX;
#endif
