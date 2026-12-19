import numpy as np
import pypatchworkpp


def _ring(r0, r1, z, noise, rng):
    n = 20000
    r, a = rng.uniform(r0, r1, n), rng.uniform(0, 2 * np.pi, n)
    z = np.full(n, z) + rng.normal(0, noise, n)
    return np.column_stack([r * np.cos(a), r * np.sin(a), z]).astype(np.float32)


def test_flatness_threshold_without_points_in_first_ring():
    """The first ring (2.7 m to 7.5 m) is inside the blind spot of the sensor."""
    rng = np.random.default_rng(0)
    params = pypatchworkpp.Parameters()
    params.enable_RNR = False
    params.enable_TGR = False  # only the thresholds decide
    pp = pypatchworkpp.patchworkpp(params)
    for _ in range(5):
        pp.estimateGround(_ring(8.0, 12.0, -1.7, 0.03, rng))

    # A raised platform, flatter than the floor seen so far, in the same ring.
    platform = _ring(8.0, 12.0, -1.3, 0.005, rng)
    pp.estimateGround(platform)
    assert len(pp.getGroundIndices()) > 0.9 * len(platform)
