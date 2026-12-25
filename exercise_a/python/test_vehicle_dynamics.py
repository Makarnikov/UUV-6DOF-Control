from dataclasses import replace
import unittest

import numpy as np

from vehicle_dynamics import VehicleParameters, state_rate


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
