# How gimbal works

This document explains the main parts of the engine in plain words. File
names point at the code that does the work.

## One step

`World.step(dt)` splits `dt` into `settings.substeps` equal parts and runs the
whole pipeline once per part:

1. Update the bounds of every awake body and move its broadphase proxy.
2. Ask the broadphase for new pairs.
3. Run the narrowphase on every pair and update its contact manifolds.
4. Build islands, wake or skip sleeping ones.
5. For each awake island: integrate velocities, solve constraints,
   integrate positions, check for sleep.

Forces added with `applyForce` act for the whole call and are cleared at the
end.

## Broadphase (`src/collision/aabb-tree.ts`, `broadphase.ts`)

Each body has one proxy in a dynamic AABB tree. A proxy stores a "fat" box:
the body's bounds plus a margin, stretched in the direction the body is
moving. As long as the body's real bounds stay inside its fat box, the tree is
not touched. When a body leaves its fat box, the proxy is removed, given a new
fat box, and inserted again.

Insertion walks down from the root and picks the side where the combined box
grows the least in surface area. After every insert or removal the path to the
root is refitted and rotated when one side is more than one level taller than
the other, which keeps queries close to logarithmic.

Only proxies that were reinserted this step are used to look for new pairs:
each one queries the tree with its fat box. A pair lives until the two fat
boxes stop overlapping. Pairs are kept in an array sorted by a key made from
the two body ids, so the solver order never depends on the shape of the tree.

Pairs are filtered before they are created: two bodies collide only if at
least one is dynamic, each body's group bits match the other's mask bits, and
no joint between them has `collideConnected` set to false.

## Bounds and speculative margins

The bounds of a moving body cover where it is now and where it will be at the
end of the step if it keeps its velocity (gravity included), plus how far its
farthest point can travel from its rotation. The same estimate, the
"motion bound", sets the contact margin for its pairs: the narrowphase keeps
contact points whose gap is smaller than the two motion bounds plus a small
base distance.

## GJK (`src/collision/gjk.ts`)

GJK finds the distance between two convex shapes using only their support
functions (the farthest point in a given direction). It works on the
Minkowski difference A - B: the shapes touch when that set contains the
origin, and their distance is the distance from the origin to that set.

GJK keeps a simplex of up to four points of A - B. Each iteration it finds the
point of the simplex closest to the origin, throws away the simplex points
that do not support that closest point, and asks for a new support point in
the direction of the origin. It stops when the new point brings no real
progress, or when the simplex encloses the origin (overlap). The closest
points on A and B come from the barycentric weights of the final simplex.

Spheres and capsules are handled as a point and a segment with a radius. GJK
runs on these "cores", and the radius is added afterwards. That is exact and
fast for round shapes. Boxes, hulls and cylinders have radius zero.

## EPA (`src/collision/epa.ts`)

When the cores overlap, GJK cannot give a direction to separate them. EPA
starts from the GJK simplex (grown into a tetrahedron around the origin) and
repeatedly pushes out the face of the polytope that is closest to the origin,
by adding the support point in that face's normal direction and rebuilding
the faces that point can see. When the closest face stops moving, its
distance is the penetration depth and its normal is the direction to separate
the shapes. Vertices and faces come from fixed pools, so EPA does not
allocate.

## Contact manifolds (`src/collision/clip.ts`, `collide-convex.ts`)

A single point from GJK or EPA is not enough to rest a box on a table. Given
the contact normal, the code asks both shapes for their feature that faces the
other one: a face polygon for boxes and hulls, a cap polygon or side segment
for cylinders, the core segment for capsules, a point for spheres.

The polygon that is better aligned with the normal becomes the reference
face. The other feature is clipped against planes through the edges of the
reference face (Sutherland-Hodgman clipping, projected along the normal), and
each remaining point is measured against the reference plane. Points farther
than the contact margin are dropped. More than four points are reduced to
four: an extreme point, the point farthest from it, and the two points that
span the largest triangles on either side.

Every point gets a feature id built from which faces and edges produced it.
Next step, a new point with the same id takes over the old point's impulses
(warm starting). If no id matches, the nearest old point within 2 cm is used.

Box against box uses the separating axis test over the 15 candidate axes
instead of GJK. Face axes are preferred over edge axes unless an edge axis is
clearly better, which keeps the reference face stable for resting boxes.

## Meshes and heightfields (`src/collision/collide-mesh.ts`)

A convex shape against a mesh is tested triangle by triangle. The triangles
come from the mesh's BVH (or the heightfield's grid cells) inside the shape's
bounds. Each triangle gets its own manifold.

The trouble with meshes is internal edges: a box sliding across a flat floor
made of many triangles touches the edges between them, and GJK may report a
normal that tilts toward the edge. The box then catches on a seam that does
not really exist. At build time the mesh records, for every edge, whether the
neighbor triangle is coplanar, bends toward the front (concave), or bends
away (convex). When a contact lies on an edge or vertex that is not convex and
not on the border, the contact uses the triangle's face normal instead. The
heightfield works out the same classification on the fly from its grid.

## Solver (`src/dynamics/contact-solver.ts`, `src/joints`)

The solver works on velocities. Each constraint is one or more rows of the
form "this combination of the bodies' velocities should be some target".
Sequential impulses visit the rows one after another, compute the impulse
that makes the row's velocity hit its target, clamp the accumulated impulse
(for example, a contact may only push), and apply the change right away. A
few passes over all rows converge to a good solution.

Contacts have a normal row per point and two friction rows along a tangent
basis that only depends on the normal. Friction at a point is limited to a
circle of radius friction times the point's normal impulse. Restitution is a
separate pass after the velocity iterations: points that were approaching
faster than the threshold (1 m/s by default) get a separating speed of
restitution times the approach speed.

Warm starting applies last step's impulses before the first iteration. For
resting bodies that is almost the final answer, so a few iterations are
enough. The sweep direction alternates between iterations, which lets impulses
travel through a stack from both ends.

Position errors are handled in two ways:

- Contacts use **split impulses**. After the velocity iterations, a second
  small solve computes "pseudo velocities" that push penetrating points apart
  (20% of the penetration beyond a 5 mm slop per step). Bodies move with real
  velocity plus pseudo velocity for this step, and then the pseudo velocity is
  thrown away. Because the push never becomes real velocity, objects do not
  bounce out of the floor.
- Joints use **Baumgarte correction**: a fraction of the position error is
  added to the row's velocity target. For joints this keeps energy closer to
  constant than split impulses do: the inward correction stands in for the
  centripetal term that a linearized constraint misses.

Joints are built from rows and blocks. A point-to-point constraint (in
ball-socket, hinge, cone-twist and fixed joints) is solved as one 3x3 block
with the inverse of its effective mass matrix, which handles long lever arms
in one step. The two axis-alignment rows of a hinge and the two
perpendicular rows of a slider are solved as 2x2 blocks. Limits are
one-sided rows that switch on when the joint gets near the limit, so the limit
is reached without overshoot. Motors are rows with a target speed and a
maximum impulse.

Integration is semi-implicit Euler: velocities are updated from forces first,
then constrained, then positions are moved with the new velocities.
Orientation is updated with the quaternion derivative and normalized. Rotation
is limited to a quarter turn per step.

## Islands and sleeping (`src/dynamics/world.ts`, `island.ts`)

Every step, dynamic bodies are grouped with union-find: two bodies join the
same island when they have contact points or share a joint. Static and
kinematic bodies do not connect islands.

Each body tracks how long its speed has stayed below a threshold. When every
body in an island has been slow for half a second, the whole island goes to
sleep: velocities are zeroed and the island is skipped. If any body in an
island is awake (because something touched it, a force was applied, or it was
moved), the whole island wakes up. A moving kinematic body wakes the bodies
it touches.

## Continuous collision

gimbal uses speculative contacts. A contact point with a positive gap does
not push; it only limits the approach speed so that the gap closes exactly by
the end of the step. Because the contact margin includes how far the bodies
can move this step (see above), a bullet that would cross a wall in one step
already has a contact with the wall's surface and stops there.

This costs nothing for slow bodies and needs no separate time-of-impact pass.
The downside is that the contact is based on the start of the step: a fast
body that would only graze an edge can be slowed by it anyway. Very fast
spinning bodies are helped by using both ends of a capsule and all corners of
a box face as contact points, and by the rotation limit per step.

## Queries (`src/query/queries.ts`)

Raycasts walk the AABB tree with a slab test and then test the shape in its
own local space (spheres, boxes, capsules, cylinders and hulls analytically,
meshes through their BVH, heightfields by stepping through grid cells).
Shape casts use conservative advancement: compute the distance with GJK, move
forward by the distance divided by the closing speed, and repeat until the
gap is below 0.1 mm. Overlap queries use the tree and then the full
narrowphase.

## Determinism and snapshots (`src/dynamics/snapshot.ts`)

The engine uses no random numbers, no wall-clock time, and no iteration over
hash maps in an order that could change. Pairs are sorted by key, islands are
built in body order, and triangle candidates are sorted. Running the same
setup twice gives bit-identical floating point results on the same platform.

`world.stateHash()` hashes the exact bits of every body's position, center of
mass, rotation and velocities. `world.saveSnapshot()` captures the dynamic
state: poses, velocities, sleep timers, broadphase boxes, every contact point
with its impulses, and every joint's accumulated impulses. Restoring it into a
world built the same way continues the simulation bit for bit, including
through a JSON round trip. Shapes and the list of bodies and joints are not
part of a snapshot.
