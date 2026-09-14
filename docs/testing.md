# What the suite asserts

`README.md` says how to run the tests. This says what they check.

What the tests actually assert, beyond "it compiles": a body falls
under gravity and comes to rest on the floor at the right height and goes to
sleep; the same inputs step to a bit-identical state twice; a kinematic body
moves toward its target while a teleport ignores what is in the way; an impulse
changes velocity immediately and a force does not; contact and activation
callbacks fire with the right bodies, and stop when cleared; rays and sweeps
hit what is there and miss what is not, with and without filters; a streaming
query sees exactly the hits a fill query collects, stops when told to, and
leaves the system steppable after its callback fails; the bulk
read-back agrees exactly with the per-body accessors; a locked body reads and
writes; a rotation that is not unit length is renormalised rather than fatal; a
body constrained to a plane stays in it; a step that runs out of contact
constraints says which cache filled; `deinit` refuses while a handle is alive
and traces why; a character settles on the floor, reports the body under it,
walks, crouches, and climbs a step within its stride; a hinge holds its axis
and its position motor drives toward a target angle; a ragdoll settles under
gravity, and releasing one that is still in the world takes it out before
destroying it rather than leaving the broad phase holding freed bodies; and a
character on a ramp is supported by it while one pressed against a wall is
not.

The bar is one characteristic test per subsystem, never one per entry point.
These cover the parts a caller most easily gets subtly wrong: a box's mass and inertia
follow from its dimensions and density; a compound's centre of mass sits where
its children put it rather than at its origin; a material attached to one mesh
triangle comes back through a ray hit as that same material and not its
neighbour's; two bodies excluded by a collision-group filter pass through each
other while the same pair in different groups do not; `collideShapeClosest`
returns the DEEPEST overlap rather than whichever the traversal reached first;
a shape cast that starts inside a mesh reports nothing under the default
back-face mode and a hit under the other; an aborted body batch leaves the
system exactly as it was; a vehicle accelerates along its forward axis, spins
every wheel, upshifts as engine RPM climbs, and brakes to rest; a tracked
vehicle turns when its two tracks run at different rates; and a world saved,
stepped further, and restored is back where the save was taken — position and
velocity both — while a restore into a world whose body set changed is refused
rather than half-applied.

Both diagnostic hooks are exercised, which took some doing — every path that
would have reached one has been turned into a returned error, so the two that
remain are deliberate: the trace hook fires on a refused `deinit`, and the
assert hook on the update-error mask, which [design.md](design.md) describes.
