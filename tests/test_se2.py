import numpy as np

from mono_rgb_grasp.calibration.se2 import estimate_se2_from_points


def test_estimate_se2_from_points():
    src = np.array([[-1.0, 0.0], [0.0, 1.0], [1.0, 0.0], [0.0, -1.0]])
    theta = np.deg2rad(30.0)
    r = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
    t = np.array([0.2, -0.4])
    dst = (r @ src.T).T + t

    tf = estimate_se2_from_points(src, dst)
    assert np.allclose(tf.R, r, atol=1e-8)
    assert np.allclose(tf.t, t, atol=1e-8)
