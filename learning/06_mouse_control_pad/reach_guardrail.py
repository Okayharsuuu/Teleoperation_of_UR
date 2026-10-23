"""reach_guardrail.py

The spherical reach limit used in the simulation, pulled out as a pure
function so it can be tested on its own.

A target is measured from the robot's shoulder. If it is farther than
MAX_REACH it gets pulled back onto the outer sphere along the same
direction. If it is closer than MIN_REACH it gets pushed out onto the
inner sphere. Direction is kept, only distance changes, so the target
slides along the boundary instead of sticking to it.
"""

import math

MIN_REACH = 0.25
MAX_REACH = 1.30


def clamp_to_reach(target, base, min_reach=MIN_REACH, max_reach=MAX_REACH):
    """Return target moved (if needed) to lie between the two spheres
    centred on base. All values are (x, y, z) in metres."""
    dx, dy, dz = (t - b for t, b in zip(target, base))
    r = math.sqrt(dx * dx + dy * dy + dz * dz)

    if r < 1e-9:
        # Exactly at the base: no direction to scale along, so push
        # straight up to the inner sphere.
        return (base[0], base[1], base[2] + min_reach)
    if r > max_reach:
        s = max_reach / r
    elif r < min_reach:
        s = min_reach / r
    else:
        return tuple(target)
    return (base[0] + dx * s, base[1] + dy * s, base[2] + dz * s)
