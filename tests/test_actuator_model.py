"""Checks on the actuator identification pipeline.

Run from the repo root, on an interpreter that has PyTorch:

    python -m unittest discover tests
"""

import dataclasses
import tempfile
import unittest

import numpy as np
import torch

from actuator_model.config import DEFAULT_CONFIG
from actuator_model.dataset import (
    AUX_TAU_MIT, EpisodeDataset, episode_signal_types, episode_tensors, stratified_split,
)
from actuator_model.features import Scaler, mit_torque, stack_history
from actuator_model.model import NSSM, build_model, predict_torques
from actuator_model.package import load_package, save_package, step_through
from actuator_model.runtime import ActuatorRuntime, IdealActuator
from actuator_model.signals import build_test_schedule, build_training_schedule
from bench.closed_loop_check import ideal_package, replay
from bench.synthetic_bench import simulate

# Small enough to run in a few seconds.
SMALL = dataclasses.replace(DEFAULT_CONFIG, episode_len=80, total_episodes=20, test_episodes=4)


def small_dataset():
    rng = np.random.default_rng(0)
    df = simulate(SMALL, build_training_schedule(SMALL, rng), rng)
    return df, EpisodeDataset(df, SMALL)


def randomised_model():
    """A model whose output layers are not at their zero initialisation."""
    torch.manual_seed(0)
    model = build_model(SMALL)
    for stage in (model.stage_electrical, model.stage_mechanical):
        torch.nn.init.normal_(stage.g_net[2].weight, std=0.5)
        torch.nn.init.normal_(stage.d_net.weight, std=0.5)
    return model.eval()


class FeatureTests(unittest.TestCase):

    def test_mit_torque_is_clipped(self):
        one = torch.ones(1)
        tau = mit_torque(one, 0 * one, 100 * one, 5 * one, 0 * one, 0 * one, 0 * one, 40.0)
        self.assertEqual(tau.item(), 40.0)
        tau = mit_torque(0.1 * one, 0 * one, 100 * one, 5 * one, one, 0 * one, one, 40.0)
        self.assertAlmostEqual(tau.item(), 100 * 0.1 - 5 * 1 + 1, places=5)

    def test_history_never_sees_a_later_row(self):
        raw = torch.arange(12, dtype=torch.float32).reshape(6, 2)
        stacked = stack_history(raw, 3)
        self.assertEqual(stacked.shape, (6, 6))
        for row in range(6):
            for lag in range(3):
                expected = raw[row - lag] if row - lag >= 0 else torch.zeros(2)
                self.assertTrue(torch.equal(stacked[row, 2 * lag:2 * lag + 2], expected))


class ModelTests(unittest.TestCase):

    def test_sequence_rollout_matches_stepping(self):
        torch.manual_seed(0)
        stage = NSSM(state_dim=4, input_dim=3, output_dim=1, hidden_dim=8)
        torch.nn.init.normal_(stage.d_net.weight)
        torch.nn.init.normal_(stage.g_net[2].weight)
        u = torch.randn(2, 10, 3)

        rolled = stage(u, torch.zeros(2, 4))
        state = torch.zeros(2, 4)
        for t in range(10):
            y, state = stage.step(u[:, t], state)
            self.assertTrue(torch.allclose(y, rolled[:, t], atol=1e-6))

    def test_untrained_model_is_the_ideal_actuator(self):
        _, dataset = small_dataset()
        scaler = Scaler(dataset.scaler.u_mean, dataset.scaler.u_std, [0.0, 0.0], [1.0, 1.0], 1.0)
        u, aux = dataset[0]
        with torch.no_grad():
            tau_motor, tau_output = predict_torques(
                build_model(SMALL), scaler, u.unsqueeze(0), aux[:, AUX_TAU_MIT].unsqueeze(0)
            )
        self.assertTrue(torch.equal(tau_motor[0], aux[:, AUX_TAU_MIT]))
        self.assertTrue(torch.equal(tau_output[0], aux[:, AUX_TAU_MIT]))


class PackageTests(unittest.TestCase):

    def test_stepping_the_package_matches_the_training_rollout(self):
        df, dataset = small_dataset()
        model = randomised_model()
        group = df[df["episode_id"] == 3]

        features, aux = episode_tensors(group, SMALL)
        with torch.no_grad():
            tau_motor, tau_output = predict_torques(
                model, dataset.scaler, dataset.scaler.normalize_u(features).unsqueeze(0),
                aux[:, AUX_TAU_MIT].unsqueeze(0),
            )

        with tempfile.TemporaryDirectory() as directory:
            runtime = ActuatorRuntime.from_trained(model, dataset.scaler, SMALL)
            save_package(directory, runtime, SMALL, rotor_inertia=0.01, within_step=0.4, extra={})
            package = load_package(directory)
            stepped_output, stepped_motor = step_through(package.module, group, SMALL)

        self.assertEqual(package.meta["kind"], "nssm")
        self.assertEqual(package.dt, SMALL.dt)
        # 0.01 + 0.4 * (kd * dt / 2 + kp * dt^2 / 6) at kp 100, kd 5, dt 5 ms
        self.assertAlmostEqual(package.armature(100.0, 5.0), 0.01 + 0.4 * (0.0125 + 100 * 25e-6 / 6))
        np.testing.assert_allclose(stepped_output[:-1], tau_output[0].numpy(), atol=1e-4)
        np.testing.assert_allclose(stepped_motor[:-1], tau_motor[0].numpy(), atol=1e-4)

    def test_ideal_actuator_loses_driving_torque_at_speed(self):
        actuator = IdealActuator(40.0, knee_speed=10.0, no_load_speed=20.0)
        zero = torch.zeros(3)
        vel = torch.tensor([0.0, 15.0, -15.0])
        # A large positive error asks for the full +40 N*m in all three cases.
        tau, _, state = actuator(torch.ones(3), zero, 1000 * torch.ones(3), zero, zero, zero, vel,
                                 actuator.initial_state(3))
        self.assertEqual(state.shape, (3, 0))
        self.assertAlmostEqual(tau[0].item(), 40.0)             # at rest: full torque
        self.assertAlmostEqual(tau[1].item(), 20.0, places=4)   # driving at 15 rad/s: half
        self.assertAlmostEqual(tau[2].item(), 40.0)             # braking: not reduced


class ClosedLoopTests(unittest.TestCase):

    def test_replaying_an_ideal_drive_reproduces_its_motion(self):
        # A bench whose actuator is the ideal one: no lag, delay, loss or noise.
        ideal_bench = dataclasses.replace(
            SMALL, syn_command_delay_rows=0, syn_current_time_constant=SMALL.dt / SMALL.syn_substeps,
            syn_kt_scale=1.0, syn_kt_saturation=0.0, syn_coulomb_friction=0.0,
            syn_viscous_friction=0.0, syn_pos_noise=0.0, syn_vel_noise=0.0, syn_torque_noise=0.0,
            no_load_speed=0.0, syn_knee_speed=1e6 - 1, syn_no_load_speed=1e6,
        )
        rng = np.random.default_rng(0)
        df = simulate(ideal_bench, build_test_schedule(ideal_bench, rng), rng)
        recorded = torch.tensor(df["pos"].to_numpy(dtype=np.float32)).reshape(-1, ideal_bench.episode_len)

        pos, vel = replay(ideal_package(ideal_bench, ideal_bench.syn_rotor_inertia), df, ideal_bench)
        self.assertEqual(pos.shape, recorded.shape)
        self.assertTrue(torch.isfinite(vel).all())
        # The motion spans tenths of a radian; the replay stays within a few
        # milliradians of it.
        self.assertLess((pos - recorded).pow(2).mean().sqrt().item(), 0.01)


class DataTests(unittest.TestCase):

    def test_synthetic_bench_writes_complete_finite_episodes(self):
        df, dataset = small_dataset()
        self.assertEqual(len(df), SMALL.total_episodes * SMALL.episode_len)
        self.assertTrue(np.isfinite(df.select_dtypes("number").to_numpy()).all())
        self.assertEqual(len(dataset), SMALL.total_episodes)
        self.assertEqual(dataset.u_data.shape, (SMALL.total_episodes, SMALL.seq_len, SMALL.feature_dim))

    def test_schedule_fills_every_episode_and_signal_type(self):
        rng = np.random.default_rng(0)
        schedule = build_training_schedule(DEFAULT_CONFIG, rng)
        self.assertEqual(len(schedule), DEFAULT_CONFIG.total_episodes)
        self.assertEqual({plan.signal_type for plan in schedule},
                         {name for name, _ in DEFAULT_CONFIG.signal_mix})
        self.assertEqual(len(build_test_schedule(DEFAULT_CONFIG, rng)), DEFAULT_CONFIG.test_episodes)

    def test_validation_split_covers_every_signal_type(self):
        df, dataset = small_dataset()
        types = episode_signal_types(df, dataset)
        train_indices, val_indices = stratified_split(types, SMALL)
        self.assertFalse(set(train_indices) & set(val_indices))
        self.assertEqual(len(train_indices) + len(val_indices), len(dataset))
        self.assertEqual({types[i] for i in val_indices}, set(types.values()))


if __name__ == "__main__":
    unittest.main()
