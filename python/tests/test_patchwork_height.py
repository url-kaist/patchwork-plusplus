import os

import numpy as np
import pypatchworkpp
import pytest

DATA_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "data")


@pytest.mark.parametrize("extra", [0.0, 2.5])
def test_classic_uses_the_given_sensor_height(extra):
    """The same scan from a higher sensor must keep its ground points."""
    scan = np.fromfile(os.path.join(DATA_DIR, "000000.bin"), np.float32).reshape(-1, 4)
    scan[:, 2] -= extra

    params = pypatchworkpp.PatchworkParams()
    params.sensor_height = 1.723 + extra
    params.ATAT_ON = False
    pw = pypatchworkpp.patchwork(params)
    pw.estimateGround(scan)

    assert pw.getHeight() == pytest.approx(params.sensor_height)
    assert len(pw.getGroundIndices()) > 0.5 * len(scan)
