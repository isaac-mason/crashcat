# CHANGELOG

## v0.0.6 (Unreleased)

- feat: replace `mathcat` dependency with the mostly API-compatible `math` package (`^0.2.0`)
  - crashcat's own api takes quaternions, not euler angles, but if you use `mathcat` alongside crashcat and move to `math` too: euler orders are now `EulerOrder.XYZ` rather than `'xyz'`, e.g. `quat.fromEuler(q, [x, y, z, EulerOrder.XYZ])`, and the order is no longer optional
  - shapes such as `box3` are imported from `math/shapes`
- feat: the `crashcat/three` entrypoint is removed. `three` is no longer a peer dependency. the three.js debug renderer and shape helpers now live in the examples (`examples/src/debug/`) - copy them into your project if you use them. alternatively, the renderer-agnostic `debug.*` api in `crashcat` returns flat line buffers (`vertices`, `colors`, `numLines`) for bodies, contacts, contact constraints and joints, which you can draw with a few reused `THREE.LineSegments` - see [`examples/src/example-debug.ts`](./examples/src/example-debug.ts)
- fix: an inverse effective mass below the smallest normal double was treated as invertible, so a body with restricted dofs could get an infinite effective mass from a tiny rotation about a locked axis
- fix: `gjkCastShape` reconstructed contact points from a support point it had already rejected
- feat: `dbvt.walk` now takes `world` first (`walk(world, dbvt, visitor)`), matching the other dbvt traversals
- refactor(dbvt): packed node layout documented in a file header, dead pooled-body guards and a redundant free-list node reset dropped, `insertLeaf` descent simplified, packed-bounds helpers renamed (`bEmpty` -> `setNodeBoundsEmpty`, `bContainsNode` -> `nodeBoundsContainsNode`, etc.)
- perf: analytic sphere-vs-box narrowphase (`collideSphereVsBox`) replaces GJK/EPA for sphere/box pairs
- perf: body-pair cache hits build contact constraints straight from the cached manifold (`addContactConstraintFromCache`) instead of rebuilding and re-matching a world-space one
- perf: world inverse inertia is memoised per body per step (`motionProperties.getWorldInverseInertia`); torque integration uses the vector form and skips torque-free bodies
- fix(triangle-mesh): every query against a scaled mesh ran in the wrong space — ray casts returned wrong fractions, and convex and sphere collides and casts missed hits entirely. all of them now run in the mesh's unscaled local space
- perf(raycast): ray vs bvh node tests use reciprocals precomputed once per query and read node bounds in place; the mesh ray cast rejects triangles against the current best hit before dividing
- fix(compound): compound queries ignored the compound's scale when placing children (a child at local (5, 0, 0) under scale 2 sat at 5 instead of 10), static compound bvh walks ran with the query in scaled space, and static compound ray casts missed for any compound away from the origin
- perf(triangle-mesh): convex vs mesh transforms each triangle vertex with one affine multiply, the mesh scale folded into the matrix, and fills each support for the convex shape once per pair on first use instead of per triangle
- perf(step): the post-solve position, world aabb and broadphase update runs per island alongside the sleep test and force reset instead of a separate pass over every active body; island objects are reused across steps; the sleep test takes its two rotated axes straight from the quaternion
- perf(solver): contact velocity solving and warm starting skip the velocity write-back for constraints that applied no impulse, and the friction caps are summed only when a friction part is active
- fix(body): a locked translation dof snapped the body to zero on that axis during the position solver instead of only stopping motion along it
- refactor(body): `rigidBody.updatePositionFromCenterOfMass` is removed - deriving a body's cached `position` and `aabb` and publishing its bounds to the broadphase (`broadphase.notifyBodyBoundsChanged`) are separate steps now
- feat: `broadphaseQuery` finds bodies by their bounds - `collideAABB`, `collideSphere`, `collidePoint`, `collideOrientedBox`, `castRay` and `castAABB` - through body collectors (`createAllBodyCollector`, `createAnyBodyCollector`, `createAllBodyCastCollector`, `createAnyBodyCastCollector`, `createClosestBodyCastCollector`), with casts reporting the fraction where they entered each body
- feat: hits no longer carry materials (`materialId`, `materialIdA`, `materialIdB` are removed). look a material up from a body and sub shape id with `rigidBody.getMaterial(body, subShapeId)`; listener manifolds and kcc contacts do the same
- feat(contacts): every shape def can give a material per sub shape id, cached contacts keep their materials, and contacts sort by a key built from their body and sub shape ids
- feat(cast): `CastRaySettings` and `CastShapeSettings` replace `collideWithBackfaces` with separate `collideWithBackfacesTriangles` and `collideWithBackfacesConvex`, and box ray casts can report exit hits
- fix(collide): collide settings default to `collideWithBackfaces: false`, and the kcc passes its back face mode through to its collides
- feat(collectors): the all-hit collectors can sort their hits, and the default cast `collisionTolerance` is 1e-4
- feat: `estimateCollisionResponse` takes the `ContactSettings` in place of `combinedFriction` and `combinedRestitution`, so it honours sensors, mass and inertia scales, surface velocity and the restitution threshold, and reports friction as one `frictionImpulse` vector in the contact plane, in place of `tangent1`, `tangent2`, `frictionImpulse1` and `frictionImpulse2`
- feat(constraint-part): position-and-velocity motors (`MotorState.POSITION_AND_VELOCITY`), and damping-only springs are soft
- feat(six-dof): `motorSettings`, one `MotorSettings` per axis, replaces `motorSpringSettings`, `motorMinForceLimit` and `motorMaxForceLimit`. rotation axes take their limits from `minTorqueLimit` and `maxTorqueLimit`, and the default translation motor spring is 2 Hz rather than 10 Hz
- feat(shapes): custom shapes (`defineShape`) take `convex: { setSupport }` in place of `category` and `setSupport`, and must provide `getMaterial`. `ShapeCategory` is removed, and `getSurfaceNormal` results no longer have a `quaternion`
- feat(support): a `Support` holds its own `getSupport` function in place of a `kind`. `SupportKind` and the standalone `getSupport` are removed
- feat(rigid-body): `numVelocityStepsOverride` and `numPositionStepsOverride` can be set at creation
- feat(kcc): sweeps are inflated by the character padding, stair walks head toward the most opposing steep contact and are cancelled when they gain no height, and convex casts honour the shrunken shape setting and collision tolerance
- fix(constraints): constraint priority must be an integer from 0 to 2^32 - 1, higher priorities solve last, and constraints of different types with equal priority solve in creation order
- fix: kinematic bodies no longer join islands, and a static body is never active, so a sleeping body jointed to one stays asleep
- fix(collision): the capsule inertia tensor counts both hemispheres, mirrored scales keep the supporting face on the right side, gjk keeps a cast's simplex so epa can continue from it, a triangle thinner than about 0.06 degrees is degenerate whatever its size, and the closest point on a triangle takes its normal from the two shortest edges
- fix(cast): reversed casts and collides swap their points, normals and materials back, closest collectors rank starting overlaps by depth, a zero-length ray inside a box is a hit at 0, and a convex cast whose normal is perpendicular to the motion is not a back face
- fix(shapes): compounds, triangle meshes, planes, cylinders, convex hulls and wrapper shapes apply scale, rotation and centre of mass correctly, and a plane works at any pose
- fix(manifold): pruning keeps all four points, edge-vs-face clipping runs both ways, and merging and pruning use the first hit's normal
- fix(sphere): sphere vs sphere reports speculative contacts
- fix(ccd): every body moves by its own shortened fraction, a contact's point comes from the manifold, and separating contacts no longer end the sweep early
- fix(solver): warm starting runs in each island's sorted order so results no longer depend on the order contacts were found, the warm start scales by at most 4 when a step is longer than the last, and each contact acts at each body's own contact point so a speculative gap no longer lengthens friction lever arms
- fix(sleep): each sleep test sphere grows just enough to hold its point's path, and a body a contact wakes has its own pairs found the same step, so a sleeping stack wakes whole
- fix(constraints): reused slots start fresh, and hinge, slider, cone and six dof constraints get fixes to anchors, limits, motors and axis changes
- fix(kcc): contacts are found in the body's space, padding is applied once, scaled and compound characters work, and accepted contacts survive rejected hits
- fix: changing a body's shape invalidates its pairs' contact cache
- fix(rigid-body): pooled slots reset their motion state, and removed bodies drop their shape
- perf: solver jacobians reduce in one sum, woken bodies test the cheap pair gates before any box, and `scalePlane` no longer allocates
- chore: `dist` is no longer tracked in git; install canaries with `crashcat@canary`
- ci: publish releases from main, and canaries when the version is already published

## v0.0.5

- feat: start using [compilecat](htps://github.com/isaacmason/compilecat) to opt-in optimize some hot-path functions
- feat: convex hull vertices are now stored as flat `number[]` SoA arrays on `ConvexHullShape` (`pointPositions`/`pointNumFaces`/`pointFaces`/`numPoints`) instead of a `ConvexHullPoint[]` array
- feat: convex support is now a single monomorphic `getSupport(out, support, direction)` over one tagged `Support` struct, filled per-pair via `setShapeSupport` (or the per-shape `set*Support` setters). The `ShapeSupportPool`, `getShapeSupportFunction`, `createShapeSupportPool`, `TransformedSupport`, and `AddConvexRadiusSupport` machinery is removed. Transform and convex-radius inflation are now folded onto the struct (`hasTransform`/`transform`, `addRadius`).
- feat: jolt-aligned `AngularFrictionConstraintPart` — friction is solved per-manifold about the contact centroid rather than per contact point. `CollisionEstimationResult` reshaped to match: the per-point `impulses: CollisionEstimationImpulse[]` array is replaced by a flat `contactImpulse: number[]` plus manifold-level `frictionImpulse1`/`frictionImpulse2`; the `CollisionEstimationImpulse` type is removed
- perf: pair discovery skips pairs that can never collide by motion type / sensor role
- fix: broadphase `castAABB` spuriously pruned in-range nodes for casts shorter than 1 unit (fraction compared against world length). It now does best-t pruning against the collector's positive early-out fraction like `castRay`, and drops the redundant per-node re-test
- fix: the CCD ray-vs-expanded-AABB early-out had the same fraction/length mismatch and could cull valid CCD candidates for sub-unit sweeps
- refactor: cast hot paths no longer use `raycast3` structs — scalar ray args throughout
- perf: dirty-gated balanced DBVT rebuild replaces Bullet's incremental-only rotation — a settled/static tree is rebuilt once into a balanced structure (leaf-preserving partial rebuild à la Jolt's `QuadTree::UpdatePrepare`, gated by a dirty flag, one tree per step) then left alone, instead of forever rotating a degenerate tree. Large static fields tree heights are vastly reduced
- perf: analytic ray-vs-box narrowphase (`castRayVsBox`) replaces the generic GJK convex cast for box shapes
- perf: broadphase `castRay` prunes nodes whose fat-AABB entry is beyond the closest hit found so far (best-t), threading the collector's early-out fraction into the walk
- perf: DBVT node storage is now two flat parallel arrays instead of a node object, mitigating pointer-chase in broadphase walk
- perf: hot dbvt traversals (`castRay`, overlap/point queries, shape cast) inline their ray-slab / aabb tests via compilecat `@optimize`, removing per-node call + array-indexing overhead
- perf: drop the redundant per-node ray-aabb re-test in the dbvt raycast — the node's stored entry distance already proves the hit
- feat: persistent body pairs — moved-only broadphase discovery (box2d style): bodies that escape their fat leaf AABB queue for pair discovery, overlapping pairs persist between frames as records with intrusive per-body edge lists, and the per-pair pose cache lives on the record. Contacts are now nested under their persistent pair record.
- perf: contact solver setup and position-solve trims — position-solve world inertia is now computed lazily on the first penetrating point (separated speculative contacts skip it), the two full inverse-inertia matrices are no longer stored per constraint (setup scratch only), and the position-solve inertia scale copy is skipped when the scale is 1
- perf: convex hull support queries accelerated by hill climbing over a vertex adjacency graph baked at shape create (auto for hulls above 32 vertices, use `bakeSupportAdjacency` to override) — warm-started within each narrowphase pair
- perf: `getSupportingFace` no longer normalizes every plane normal for uniformly-scaled convex hulls (one sqrt per face per call removed)
- perf: EPA hull builder restructured to flat `number[]` arrays (triangles/edges/silhouette stack as stride-indexed parallel arrays instead of pooled objects)
- fix: issues with nested usage of reversedCollideShapeVsShape
- feat: change build setup so d.ts files are compatible with typescript NodeNext module resolution
- feat: update mathcat from v0.0.11 to v0.0.13
- feat: double-buffered cached contact manifolds — warm-start λ matching now reads the previous step's data instead of aliasing this step's writes
- fix: stack stability — corrected inverted motion-type swap in narrowphase so collision detection runs in the dynamic body's local space
- feat: jolt-style body-pair contact cache — skip GJK/EPA when bodies stay within 1mm/1° of last fresh narrowphase pose, reconstructing the manifold from cached body-local data
- fix: debug.* drawing for scaled and plane shapes
- fix: CCD (LINEAR_CAST) contacts now fire the contact listener on the step of impact. Previously `onContactAdded`/`onContactPersisted` were never called for continuous collisions, so contacts only surfaced a step later via the discrete narrowphase (and not at all when a body rebounded clear)
- perf: allocations in convex-radius shrink removed

## v0.0.4

- fix: convex hull shapes no longer recenter geometry around center of mass. points and planes are now stored in the original shape space, fixing common misalignment problems between physics and visual meshes. COM is still computed and stored for dynamics (inertia, integration).
- fix: KCC characters getting stuck when surrounded by steep slopes due to penetration recovery velocity being included in vertical wall constraints
- fix: incorrect closest-point-on-edge in convex hull builder, increase coplanar tolerance to fix degenerate hulls
- feat: defer DOF masking in contact solver to single write-back per constraint
- feat: reduce convex radius if too big for shape
- feat: added `debugRenderer.dispose` method to `crashcat/three` debug renderer utility
- feat: add `debug.body`, `debug.shape` debug utilities
- feat: remove debug assertions from production builds

## v0.0.3

- feat: minor refactors in dbvt
- fix: `debug.bodies` output for capsule, sphere

## v0.0.2

- feat: add `StaticCompoundShape`, alternative to `CompoundShape` with a BVH for faster queries
- feat: early exit velocity solving for island when converged
- feat: rename `kcc.setRotation()` to `kcc.setQuaternion()`
- feat: add `estimateCollisionResponse()` utility for estimating collision impulses from contact manifolds
- feat: change `castRayVsShape` signature to flatten `ray: Raycast3` to `originX, originY, originZ, directionX, directionY, directionZ, length`
- feat: export `kcc.DEFAULT_KCC_SETTINGS`
- feat: add renderer agnostic `debug` utils for drawing debug lines for bodies, contacts, joints
- feat: update mathcat to v0.0.11, update `Box3` usage, changed from `[min: Vec3, max: Vec3]` to `[minX, minY, minZ, maxX, maxY, maxZ]`

## v0.0.1

- Initial release!
