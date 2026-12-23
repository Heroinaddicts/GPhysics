# GPhysics

GPhysics is a pure C++ physics backend privately linked into GRuntime.
It supports **Jolt Physics 5.6.0** (MIT, commit
`e77f175595e64cb44218cc9d9d56fc365ad0e36a`) and **NVIDIA PhysX CPU 5.9.1**
([Apache-2.0](https://github.com/NVIDIA-Omniverse/PhysX/blob/4f5f47733d72bc0966af6b1e469eb76acbae7d69/physx/LICENSE.md),
commit `4f5f47733d72bc0966af6b1e469eb76acbae7d69`). CMake downloads the
pinned archives into the build dependency directory and verifies their SHA-256.
The upstream source and generated files are not part of the Editor/Runtime SDK.

Both SDKs are private static dependencies by default. The public constant
`DefaultPhysicsBackend` selects Jolt on macOS and PhysX CPU on every other
target, including iOS. This platform default is independent of the compiled
set. An unavailable choice fails explicitly. Specify Jolt explicitly for a
Jolt-only build on Windows or Linux. Choose a backend when creating a world,
and use the same choice to cook and restore its meshes.
No CUDA runtime or NVIDIA GPU is required. See [后端选择、精度和生命周期](Backends.md)
for the initialization and failure contracts, platform notes and test matrix.

### World coordinates

`WorldPoint` stores a world position in metres as three doubles.
`WorldPose` uses it for rigid body creation, teleports, kinematic targets and
state readback. Contact points and ray hits use the same world space.
`LocalPose` stores collider offsets in single precision. Mesh vertices, shape
dimensions, rotations, normals, velocities and forces also use single precision.
The private Jolt build enables `DOUBLE_PRECISION`. Its precision feature bit
is part of the mesh artifact format hash, so prepared geometry for this build
must be cooked with the matching backend.

`World::Raycast` takes a world origin and a double displacement (`Vector3d`).
It returns the nearest accepted collider, distance in metres and fraction of
the full segment. The broad phase encloses the double endpoints using outward
rounding. Candidate bounds limit the narrow phase to occupied intervals.
Jolt takes a float displacement and fraction for each cast. The Jolt backend uses
512 m segments and computes hit positions near the candidate in double. For an
individual body spanning more than 131,072 m along the ray, the segment length
grows to bound the number of narrow-phase casts on long misses.
The acceptance limits are 0.1 mm for short static rays and 1 cm for 10 km and
100 km non-grazing rays. Geometry expressed in shape-local float coordinates
must itself preserve the required detail.
PhysX clips each query in double against the bounds of each candidate leaf,
then casts in a frame centred on the target. Scene origins do not limit queries.
Raycasts, shape casts and body sweeps share a per-world cache of leaf bounds.
The first query after a step or a moving body teleport refreshes moving leaves.
Adding, replacing or removing bodies and teleporting static bodies invalidate
the full cache.

### Translational body sweeps

`World::Sweep(key, displacement, safeFraction, error)` casts a body's attached
shapes from their current simulation pose at fixed orientation. The displacement
is a world-space vector in metres. A successful query returns the first blocking
fraction in [0, 1]. Multiply the **whole vector** by this fraction to obtain
the allowed translation. A clear path or a zero displacement returns 1.
The query leaves poses, velocities, sleep state and contact events unchanged.

Jolt uses the current centre of mass as the double-precision origin for
its float narrow phase. PhysX checks candidate leaves in local coordinates
and handles tangential mesh contacts in [the query backend](PhysX/Queries.cpp).
Both backends skip the source body and triggers on either
side and test both collision masks per pair of compound leaves. A kinematic
body can therefore query a static obstacle. At initial contact or overlap,
only motion farther into the surface blocks the cast. Tangential and separating
motion can still encounter a different obstacle later along the segment.

Box, sphere, capsule and convex hull leaves can be swept. Triangle meshes
can be targets only. A missing body, absent solid geometry, unsupported source,
invalid displacement or invalid hit returns false with a diagnostic and a
zero fraction. The standalone `GPhysics.Sweep` (Jolt) and `GPhysics.Sweep.PhysX`
tests cover these cases.

### Independent shape queries

`World::CastShape` translates a temporary sphere, capsule or box at a fixed
world orientation. Pass a zero displacement to test initial penetrations
deeper than 0.1 mm. The query never registers a body or advances simulation.
It returns one result per accepted collider. Read `hits.front()` on success
for the nearest hit. A miss clears both outputs. Invalid queries clear the
hits and supply a diagnostic. See the [design and tests](ShapeQueries.md)
for contact directions, tolerances, ordering and filters.

### World ownership and contacts

Runtime owns fixed-step scheduling and all node/component identities. GPhysics
only owns bodies, collision shapes and value contacts. Shape user data preserves
the Runtime's per-Collider mapping through compound bodies. Contact manifold
reduction is disabled in Jolt to preserve distinct Collider material/Trigger identities.
Jolt worker callbacks collect values under a multi-producer queue lock. PhysX
collects per-shape contact manifolds at result fetch, including sensors. A
PhysX world shares immutable materials with identical coefficients and combine
modes across shapes. Each shape keeps its own filter and collider identity.
The world retains contact values independently of each regional scene, so
removing a region preserves the final exit event. Runtime
subscribers are invoked only after `World::Step` returns.

PhysX uses the temporal Gauss-Seidel solver (TGS) with static friction enabled.
This reduces the tendency of a sliding contact to pull a stationary body back
towards an old friction anchor. Its triangle mesh cooker keeps all edges active
to support rounded shapes on shallow ridges. This increases contact generation
work. PhysX mesh artifacts use format version 2 and must be cooked again when
the format identity changes.

The backend provides Box, Sphere, Capsule, triangle-mesh and convex-hull shapes, compound bodies,
Dynamic/Kinematic/Static motion, forces/impulses, collision masks, CCD and raycasts.
Non-convex triangle meshes support Static and Kinematic bodies; Dynamic bodies
and Triggers require a convex hull. Convex cooking is subject to the selected
SDK's vertex and face limits. Cooking failures are reported. Referenced vertices, indices,
finite positions and nondegenerate triangles are validated. `CookMeshGeometry`
returns the actual radius-zero hull for Runtime's editor/debug wireframes without
creating a physics World. Runtime caches source decoding and body-local affine
geometry by provider revision, mesh identity and relative transform; body-only
translation/rotation does not re-read or re-cook the mesh. Mesh transforms bake
nonuniform/mirrored scale (with corrected winding), including static child shear.
Static pairs do not generate simulation contacts. EmptyShape allows a Rigidbody
without Collider geometry to continue moving under gravity without contact.

Physics materials have one friction coefficient, restitution and independent
combine modes. The selected mode priority is Maximum > Multiply > Minimum >
Average. Large finite pair values are reduced in double precision and clamped
to finite float before passing to Jolt. PhysX uses the same coefficient for
static and dynamic friction and limits it to 1e8 for float solver arithmetic.

Runtime validates positive, orthogonal TRS transforms. Box colliders accept
nonuniform positive scale; Sphere/Capsule currently require uniform world scale.
Shear and singular/negative scale are reported as unsupported. Locking all six
degrees of freedom uses a zero-velocity kinematic carrier, while the
public body retains its configured motion type and collision/trigger semantics.
The carrier rejects accumulated motion from forces and velocities; unlocking
restores the configured dynamic/kinematic behavior. Physics poses
are separate from authoring values and reset when gameplay ends. Joints,
character controllers and ragdolls are outside the public interface.

The Runtime SDK exposes each supported Rigidbody setting through
`IRigidbodyComponent`: enabled state, motion type, mass, gravity factor, linear
and angular damping, continuous collision detection and constraints. Individual
setters preserve unrelated settings and return `false` on invalid input, just
like the atomic `GetSettings` / `SetSettings` transaction. For example:

```cpp
body->SetMass(2.0f);
body->SetPositionFrozen(GRuntime::PhysicsAxis::X, true);
body->SetRotationFrozen(GRuntime::PhysicsAxis::Z, true);
body->SetConstraints(GRuntime::PhysicsConstraint::FreezeAll);
body->SetConstraints(GRuntime::PhysicsConstraint::None);
```

Constraints use world axes. FreezeAll preserves Rigidbody ownership and contact
subscriptions, consumes force/impulse commands without storing them, and keeps
linear/angular velocity at zero. Unlocking starts without accumulated movement;
new commands then work normally. Explicit teleport remains available. Settings
reach the backend at the next fixed step or the host's zero-time
`SynchronizePhysics` safe point; changing a property never runs an extra game tick.

Runtime raycasts can exclude the querying character without changing its Layer:

```cpp
GRuntime::PhysicsQuerySettings query;
query.IgnoredObjectIDs = {character->GetInstanceID()};
query.IncludeTriggers = false;
GRuntime::PhysicsRaycastHit hit;
std::string error;
const bool grounded = runtime->Raycast(character->GetScene(),
    {footPosition, {0, -1, 0}}, probeDistance, hit, query, error);
```

`IgnoredObjectIDs` contains live Runtime object identities, not Scene/Prefab
FileIDs. An ignored object excludes all its own Colliders. A Rigidbody owner
also excludes child Colliders attached to that compound body. Ignoring just one
child leaves the compound's other Colliders queryable. Independent descendant
Rigidbody bodies are not recursively excluded; add their object IDs explicitly
when excluding an entire hierarchy. Missing, duplicate, and other-scene IDs have
no effect. The collision mask and trigger policy still apply to every remaining
Collider. A miss returns `false` with an empty error and a cleared hit; invalid
parameters or synchronization failures return `false` with an error.

## Standalone build and tests

Run these commands from the GPhysics repository root with a C++20 compiler.
From the parent repository, use `-S GameSprout/GPhysics` instead of `-S .`.
The parent repository's MSVC Debug optimization helper is optional. A standalone
checkout without it uses the toolchain's Debug flags.

```sh
cmake -S . -B /tmp/gamesprout-gphysics -G Ninja -DGPHYSICS_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/gamesprout-gphysics --parallel 10
ctest --test-dir /tmp/gamesprout-gphysics --no-tests=error --output-on-failure
```

For an offline build, pass `-DFETCHCONTENT_SOURCE_DIR_GAMESPROUT_JOLT=<path>`
and `-DFETCHCONTENT_SOURCE_DIR_GAMESPROUT_PHYSX=<path>` for the enabled SDKs.
The PhysX path contains the `physx/` directory. To omit a backend, use
`-DGPHYSICS_ENABLE_JOLT=OFF` or `-DGPHYSICS_ENABLE_PHYSX=OFF`.
For a multi-configuration
generator, omit `-DCMAKE_BUILD_TYPE=Release`, build with `--config Release`
and run CTest with `-C Release`.

`GPhysics.WorldPrecision` checks fixed-step motion, contacts, sleeping and CCD
at the origin and at 10 km and 100 km offsets.
`GPhysics.RayPrecision` checks long rays, sub-millimetre broad-phase targets,
compound leaves, filters and segment boundaries.
`GPhysics.SurfaceContacts` checks shared edges, small changes of grade,
wall normals, sliding stops, resting inclines, drops and stack stability.
`GPhysics.Regions` checks contacts and queries across multiple regions,
including kinematic triggers with no dynamic body present. Run
`Tests/GPhysicsRegionChecksPhysX --benchmark` or
`Tests/GPhysicsRegionChecks --benchmark` (Jolt) from the build directory for
an optional [500-body timing comparison](Backends.md#可选的多区域耗时对照).
Use `--terrain` on the same executables for layered capsule pairs on triangle
meshes with static obstacles. The six cases measure stable ground contact,
cell crossings and in-place replacement with one or six collision layers.
The suite contains 19 checks with both backends or 10 with one backend.

See upstream [license](https://github.com/jrouwe/JoltPhysics/blob/v5.6.0/LICENSE)
and [architecture](https://jrouwe.github.io/JoltPhysics/) for engine constraints.

## Reusing cooked mesh leaves

A World or shared MeshCookCache retains up to 32 MiB by default for comparison
geometry and backend shape accounting. Triangle meshes and
convex hulls use separate recipes. A content fingerprint only selects candidate
entries: every vertex's original float bits and every index must also match.
No quantization, approximate match, or borrowed geometry pointer is retained.
Oversized entries and a full budget fall back to ordinary cooking.

Cached geometry holds no collider identity. Jolt resolves a leaf through the
owning body's shape settings and compound index. PhysX uses a separate shape
per collider with shared immutable mesh data. Queries apply the collider
exclusions and query mask individually.
Removing/replacing one body does not mutate another body's shared shape.

`World::GetMeshCookStatistics()` is a backend-only value diagnostic for cook
calls, cache hits, retained shapes and retained bytes; it adds no Runtime SDK
virtual method or Editor dependency. An external cache must outlive all worlds
borrowing it. Live bodies retain their own native geometry references.
