from dataclasses import replace
import unittest

import numpy as np

from thruster_geometry import configuration_matrix
from vehicle_dynamics import HEAVY_BENCHMARK, VehicleParameters, state_rate


class TestVehicleDynamics(unittest.TestCase):
    def setUp(self):
        self.parameters = VehicleParameters(
            mass=11, inertia=(0.1, 0.1, 0.1), added_inertia=(0,) * 6,
            fluid_density=1000, displaced_volume=0.011, center_of_buoyancy=(0, 0, -0.05),
            linear_damping=(0,) * 6, quadratic_damping=(0,) * 6,
        )

    def test_neutral_level_equilibrium(self):
        np.testing.assert_allclose(state_rate(np.zeros(12), np.zeros(6), self.parameters),
                                   0, atol=1e-12)

    def test_surge_with_and_without_added_mass(self):
        wrench = [20, 0, 0, 0, 0, 0]
        for added_mass in (0, 2):
            with self.subTest(added_mass=added_mass):
                parameters = replace(self.parameters, added_inertia=(added_mass, 0, 0, 0, 0, 0))
                expected = np.zeros(12)
                expected[6] = 20 / (11 + added_mass)
                np.testing.assert_allclose(state_rate(np.zeros(12), wrench, parameters),
                                           expected, atol=1e-12)

    def test_roll_restoring_acceleration(self):
        state = np.zeros(12)
        state[3] = np.pi / 6
        expected = np.zeros(12)
        expected[9] = -11 * 9.81 * 0.05 * 0.5 / 0.1
        np.testing.assert_allclose(state_rate(state, np.zeros(6), self.parameters),
                                   expected, atol=1e-12)

    def test_coriolis_redirects_velocity_without_doing_work(self):
        state = np.zeros(12)
        state[6:] = [2, 0, 0, 0, 0, 1]
        rate = state_rate(state, np.zeros(6), self.parameters)
        np.testing.assert_allclose(rate[6:], [0, -2, 0, 0, 0, 0], atol=1e-12)
        self.assertAlmostEqual((state[6:] * [11, 11, 11, 0.1, 0.1, 0.1]) @ rate[6:], 0)


class TestHeavyBenchmark(unittest.TestCase):
    def test_free_heave(self):
        rate = state_rate(np.zeros(12), np.zeros(6), HEAVY_BENCHMARK)
        self.assertAlmostEqual(rate[8], 0.982 / 32.18)

    def test_original_surge_exceeds_demo_limit(self):
        state = np.zeros(12)
        state[6] = 0.4
        rate = state_rate(state, np.zeros(6), HEAVY_BENCHMARK)
        required = -rate[6] * 19.86
        self.assertAlmostEqual(required, 28.04)
        self.assertGreater(required, 2 * np.abs(configuration_matrix()[0]).sum())

    def test_steady_wrench_after_t1_loss(self):
        state = np.zeros(12)
        state[6:8] = [0.08, -0.04]
        # Include the horizontal added-mass yaw moment and a 2 N downward load.
        wrench = np.array([1.9984, -0.3472, -2.982, 0, 0, -0.002432])
        available = configuration_matrix()[:, 1:]
        forces = np.linalg.pinv(available) @ wrench
        self.assertLess(np.max(np.abs(forces)), 2)
        applied = available @ forces + [0, 0, 2, 0, 0, 0]
        rate = state_rate(state, applied, HEAVY_BENCHMARK)
        np.testing.assert_allclose(rate[6:], 0, atol=1e-12)
