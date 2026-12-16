"""Contract and behavioral tests for dd_detm and dd_hismc controller plugins."""
import math
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'ROS2_src/K7_ros2/src/k7_control')]

from k7_control import plugins


class DataDrivenPluginTests(unittest.TestCase):
    def _obs(self, pose=(0.0, 0.0, 0.0), speed=0.10, yaw_rate=0.0, stamp=1.0, leader=None):
        obs = dict(pose=pose, stamp=stamp, speed=speed, yaw_rate=yaw_rate, angles=None, ranges=None)
        if leader is not None:
            obs['leader'] = leader
        return obs

    def _ref(self, path=None, speed_limit=0.15):
        if path is None:
            path = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
        return dict(path=path, frame_id='odom', speed_limit=speed_limit, point='axle', poses=(), speeds=())

    def test_catalog_registers_both_plugins_for_no_perception(self):
        cat = plugins.catalog()
        for name in ('dd_detm', 'dd_hismc'):
            self.assertIn(name, cat)
            spec = cat[name]
            self.assertEqual(spec['reference_point'], 'axle')
            self.assertNotIn('scan', spec['inputs'])
            self.assertIn('odom', spec['inputs'])
            self.assertIn('leader_state', spec['inputs'])
            defaults = {k: v['default'] for k, v in spec['parameters'].items()}
            self.assertEqual(plugins.check_params(spec, defaults), defaults)

    def test_detm_modes_reset_and_bounds(self):
        for mode in (0, 1, 2):
            ctrl = plugins.implementation('dd_detm')(dict(role=0, trigger_mode=mode, max_hold_s=0.25))
            # Pre-release armed zero output must stay zero and not trigger.
            v0, w0, d0 = ctrl.step(self._obs(speed=0.0), self._ref(speed_limit=0.0), 0.05)
            self.assertEqual((v0, w0), (0.0, 0.0))
            self.assertEqual(d0['triggered'], 0)
            self.assertFalse(ctrl.initialized)

            # Active tracking on straight and curved paths stays finite and within K7 bounds.
            t0 = time.monotonic()
            triggers = 0
            for k in range(20):
                obs = self._obs(pose=(0.01 * k, 0.02 * math.sin(0.2 * k), 0.05), speed=0.12, stamp=1.0 + 0.05 * k)
                v, w, dbg = ctrl.step(obs, self._ref(speed_limit=0.15), 0.05)
                self.assertTrue(math.isfinite(v) and math.isfinite(w))
                self.assertGreaterEqual(v, 0.0)
                self.assertLessEqual(v, 0.15 + 1e-6)
                self.assertLessEqual(abs(w), 1.2 + 1e-6)
                self.assertGreaterEqual(v - w * 0.329 / 2.0, -1e-9)
                self.assertGreaterEqual(v + w * 0.329 / 2.0, -1e-9)
                triggers += int(dbg['triggered'])
            elapsed_ms = (time.monotonic() - t0) * 1000.0 / 20.0
            self.assertLess(elapsed_ms, 10.0)
            if mode == 0:
                self.assertEqual(triggers, 20)
            else:
                self.assertGreaterEqual(triggers, 1)
                self.assertLessEqual(triggers, 20)

            ctrl.reset()
            self.assertFalse(ctrl.initialized)
            self.assertEqual(ctrl.trigger_count, 0)

    def test_hismc_follower_initial_surface_zero_and_disturbance_isolation(self):
        leader_obs = dict(
            stamp=1.0,
            pose=(0.8, 0.0, 0.0),
            speed=0.12,
            yaw_rate=0.0,
            accel=(0.05, 0.0),
            slot=(0.9, 0.5),
            event_seq=1,
            tx_reason=1,
        )
        ctrl = plugins.implementation('dd_hismc')(dict(
            role=1, enable_ism=1, enable_ff=1, boundary_layer=0.05, disturb_amp=0.10, offset_mode=1
        ))
        # First active step with non-zero initial formation error must satisfy s_f(0) = 0.
        v1, w1, d1 = ctrl.step(self._obs(pose=(0.0, 0.0, 0.0), speed=0.05, leader=leader_obs), self._ref(speed_limit=0.25), 0.05)
        self.assertAlmostEqual(d1['s_norm'], 0.0, places=9)
        self.assertGreaterEqual(v1, 0.0)
        self.assertLessEqual(v1, 0.25 + 1e-6)
        self.assertGreater(d1['theta_f'], 0.0)

        # Subsequent step with error evolution activates sliding surface and bounded switching control.
        leader_obs['pose'] = (0.81, 0.0, 0.02)
        v2, w2, d2 = ctrl.step(self._obs(pose=(0.01, -0.02, 0.01), speed=0.08, leader=leader_obs), self._ref(speed_limit=0.25), 0.05)
        self.assertTrue(math.isfinite(v2) and math.isfinite(w2))
        self.assertGreaterEqual(v2, 0.0)
        self.assertLessEqual(v2, 0.25 + 1e-6)
        self.assertGreater(abs(d2['disturb_x']) + abs(d2['disturb_y']), 0.0)

        # Leader nominal broadcast must not contain injected disturbance.
        l_ctrl = plugins.implementation('dd_hismc')(dict(role=0, disturb_amp=0.15))
        l_clean = plugins.implementation('dd_hismc')(dict(role=0, disturb_amp=0.0))
        obs = self._obs(pose=(0.0, 0.0, 0.0), speed=0.10)
        _, _, dl_dist = l_ctrl.step(obs, self._ref(speed_limit=0.15), 0.05)
        _, _, dl_clean = l_clean.step(obs, self._ref(speed_limit=0.15), 0.05)
        self.assertAlmostEqual(dl_dist['ax_nom'], dl_clean['ax_nom'], places=9)
        self.assertAlmostEqual(dl_dist['ay_nom'], dl_clean['ay_nom'], places=9)

        ctrl.reset()
        self.assertFalse(ctrl.initialized)

        # Disturbance time-window gating must be zero outside [t_start, t_end] and active inside.
        w_ctrl = plugins.implementation('dd_hismc')(dict(
            role=0, disturb_amp=0.10, disturb_t_start=0.10, disturb_t_end=0.25
        ))
        _, _, dw0 = w_ctrl.step(self._obs(speed=0.10), self._ref(speed_limit=0.15), 0.05)  # t=0.00
        self.assertEqual(abs(dw0['disturb_x']) + abs(dw0['disturb_y']), 0.0)
        w_ctrl.step(self._obs(speed=0.10), self._ref(speed_limit=0.15), 0.05)              # t=0.05
        _, _, dw2 = w_ctrl.step(self._obs(speed=0.10), self._ref(speed_limit=0.15), 0.05)  # t=0.10
        self.assertGreater(abs(dw2['disturb_x']) + abs(dw2['disturb_y']), 0.0)
        for _ in range(4):
            _, _, dw_end = w_ctrl.step(self._obs(speed=0.10), self._ref(speed_limit=0.15), 0.05)  # up to t=0.30
        self.assertEqual(abs(dw_end['disturb_x']) + abs(dw_end['disturb_y']), 0.0)


if __name__ == '__main__':
    unittest.main()
