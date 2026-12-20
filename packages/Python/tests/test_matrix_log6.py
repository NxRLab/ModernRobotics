"""Regression coverage for roundoff at the SE(3) half-turn boundary."""

import unittest

import numpy as np
from numpy.testing import assert_allclose

import modern_robotics as mr


class TestHalfTurnRoundoff(unittest.TestCase):
    def setUp(self):
        self.axis = np.array([1.0, 1.0, 0.0]) / np.sqrt(2.0)
        # The exact half-turn has trace -1; this construction rounds below it.
        self.rotation = 2.0 * np.outer(self.axis, self.axis) - np.eye(3)
        self.assertLess((np.trace(self.rotation) - 1.0) / 2.0, -1.0)
        assert_allclose(self.rotation.T @ self.rotation, np.eye(3), atol=1e-15)
        self.target = mr.RpToTrans(self.rotation, [1.0, 2.0, 3.0])

    def test_matrix_log_round_trip(self):
        for translation in ([0.0, 0.0, 0.0], [1.0, 2.0, 3.0]):
            with self.subTest(translation=translation):
                transform = mr.RpToTrans(self.rotation, translation)
                logarithm = mr.MatrixLog6(transform)
                self.assertTrue(np.isfinite(logarithm).all())
                assert_allclose(mr.MatrixExp6(logarithm), transform, atol=1e-12)

    def test_screw_trajectory_endpoints_and_midpoint(self):
        for method in (3, 5):
            with self.subTest(method=method):
                poses = mr.ScrewTrajectory(np.eye(4), self.target, 2.0, 9, method)
                self.assertTrue(np.isfinite(poses).all())
                assert_allclose(poses[0], np.eye(4), atol=1e-12)
                assert_allclose(poses[-1], self.target, atol=1e-12)
                assert_allclose(poses[4] @ poses[4], self.target, atol=1e-12)

    def test_inverse_kinematics_reaches_half_turn(self):
        screws = np.r_[self.axis, np.zeros(3)].reshape((6, 1))
        target = mr.RpToTrans(self.rotation, np.zeros(3))
        for inverse, forward in ((mr.IKinBody, mr.FKinBody),
                                 (mr.IKinSpace, mr.FKinSpace)):
            with self.subTest(solver=inverse.__name__):
                angles, success = inverse(
                    screws, np.eye(4), target, np.zeros(1), 1e-6, 1e-6
                )
                self.assertTrue(success)
                self.assertTrue(np.isfinite(angles).all())
                assert_allclose(forward(np.eye(4), screws, angles), target, atol=1e-12)

    def test_regular_matrix_log_round_trips(self):
        translation = [1.0, 2.0, 3.0]
        transforms = (
            np.eye(4),
            mr.RpToTrans(np.eye(3), translation),
            mr.RpToTrans(mr.MatrixExp3(mr.VecToso3([0.1, -0.3, 0.6])), translation),
            mr.RpToTrans(np.diag([1.0, -1.0, -1.0]), translation),
        )
        for index, transform in enumerate(transforms):
            with self.subTest(case=index):
                logarithm = mr.MatrixLog6(transform)
                self.assertTrue(np.isfinite(logarithm).all())
                assert_allclose(mr.MatrixExp6(logarithm), transform, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
