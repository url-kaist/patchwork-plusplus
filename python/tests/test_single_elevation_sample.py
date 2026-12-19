import numpy as np
import pypatchworkpp


def test_sensor_height_after_one_patch_in_first_ring():
    """One ground patch in the first ring must not reset the sensor height to zero."""
    rng = np.random.default_rng(0)
    n = 500
    r, a = rng.uniform(3.0, 7.0, n), rng.uniform(0.05, 0.35, n)  # inside one sector
    cloud = np.column_stack(
        [r * np.cos(a), r * np.sin(a), -1.7 + rng.normal(0, 0.02, n)]
    ).astype(np.float32)

    params = pypatchworkpp.Parameters()
    params.enable_RNR = False
    pp = pypatchworkpp.patchworkpp(params)
    pp.estimateGround(cloud)
    assert abs(pp.getHeight() - 1.7) < 0.1
