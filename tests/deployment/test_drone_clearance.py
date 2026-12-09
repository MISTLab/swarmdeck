import numpy as np

from tools import drone_clearance


def wall(x):
    """A 20 m by 10 m wall in the plane x = ``x``, as two triangles."""
    a, b, c, d = (x, -10, -5), (x, 10, -5), (x, 10, 5), (x, -10, 5)
    return np.array([[a, b, c], [a, c, d]], dtype=np.float32)


def test_the_clearance_is_the_distance_to_the_mesh_by_phase_without_the_pad_column():
    # On the pad, 0.1 m from the wall: the take-off column is left out.
    # Exploring it passes 0.3 m from the wall for 0.5 s; in Home 0.6 m.
    track = [(t, 0.9, 0.0, 0.0) for t in (0.0, 1.0)]
    track += [(10.0 + 0.1 * i, 0.5, 5.0, 1.5) for i in range(10)]
    track += [(11.0 + 0.1 * i, 0.7, 5.0, 1.5) for i in range(5)] + [
        (11.5, 0.5, 5.0, 1.5)
    ]
    track += [(30.0 + 0.1 * i, 0.4, 5.0, 1.5) for i in range(5)]
    result = drone_clearance.clearance(np.array(track), wall(1.0), 5.0, home_s=30.0)
    exploring, home = result["exploring"], result["home"]
    assert abs(exploring["min_m"] - 0.3) <= 0.04
    assert exploring["t_s"] == 6.0 and exploring["at"] == [0.7, 5.0, 1.5]
    assert exploring["within_rotor_s"] == 0.5
    assert abs(home["min_m"] - 0.6) <= 0.04 and home["within_rotor_s"] == 0.0
