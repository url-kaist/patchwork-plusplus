import os

import numpy as np
import pypatchworkpp

DATA_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "data")


def test_empty_patches_do_not_create_planes():
    """num_min_pts = 0 (as in the ROS 2 launch file) must not judge empty patches."""
    scan = np.fromfile(os.path.join(DATA_DIR, "000000.bin"), np.float32).reshape(-1, 4)
    scan = scan[scan[:, 0] > 0]  # the rear half of the patches is empty

    params = pypatchworkpp.Parameters()
    params.num_min_pts = 0
    pp = pypatchworkpp.patchworkpp(params)
    pp.estimateGround(scan)

    # One centre per judged patch; every one must lie where there are points.
    assert np.all(pp.getCenters()[:, 0] > 0)
    assert len(np.unique(pp.getCenters(), axis=0)) == len(pp.getCenters())
