"""Synthetic FLU propeller geometry shared by Blender and offline sweep checks."""

HEIGHT_M = 0.027  # Propeller plane above the FCU, in metres.
# Radius fraction of the envelope, half chord, sweep and half twist height.
TIP = (0.93, 0.006, -0.006, 0.0005)
# ArduPilot Quad X, AP_MotorsMatrix::setup_quad_matrix. Motor order, not test
# order. FLU signs of hub X, Y and spin about +Z (CCW viewed from above).
MOTORS = ((1, -1, 1), (-1, 1, 1), (1, 1, -1), (-1, -1, -1))

# The two round rails bridge the gaps between adjacent rotor envelopes.
RIM_FRACTION = 0.954
RAIL_Z = (-0.0195, 0.0335)  # FLU metres, bottom and top centrelines.


def guard_rails(body):
    """Yield four local boxes covering the straight spans and their couplers."""
    hub = body["hub_xy_m"]
    offset = hub + RIM_FRACTION * body["rotor_radius_m"]
    for sign in (-1, 1):
        side = "+" if sign > 0 else "-"
        z = sum(RAIL_Z) / 2
        length = 2 * hub + 0.014
        size = RAIL_Z[1] - RAIL_Z[0] + 0.014
        yield f"rail{side}x", (offset * sign, 0.0, z), (0.014, length, size)
        yield f"rail{side}y", (0.0, offset * sign, z), (length, 0.014, size)
