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


    def test_hismc_disturb_role_mask_isolation_and_theta_invariance(self):
        leader_obs = dict(
            stamp=1.0,
            pose=(0.8, 0.0, 0.0),
            speed=0.15,
            yaw_rate=0.05,
            accel=(0.02, 0.01),
            slot=(0.9, 0.5),
            event_seq=1,
            tx_reason=1,
        )
        base_params = dict(
            enable_ism=1,
            enable_ff=1,
            boundary_layer=0.05,
            disturb_amp=0.08,
            disturb_freq=0.25,
            disturb_t_start=0.0,
            disturb_t_end=150.0,
            theta_max=0.35,
            accel_limit=0.50,
            offset_mode=1,
        )
        # Validate parameter bounds through manifest check_params
        spec = plugins.catalog()['dd_hismc']
        for valid_mask in (0, 1, 6, 7):
            checked = plugins.check_params(spec, dict(disturb_role_mask=valid_mask))
            self.assertEqual(checked['disturb_role_mask'], valid_mask)
        with self.assertRaises(ValueError):
            plugins.check_params(spec, dict(disturb_role_mask=8))
        with self.assertRaises(ValueError):
            plugins.check_params(spec, dict(disturb_role_mask=-1))

        # Helper to run 2 steps so elapsed > 0 and phase is tested at both t=0 and t=0.05
        def run_role(role, mask):
            p = dict(base_params, role=role, disturb_role_mask=mask)
            ctrl = plugins.implementation('dd_hismc')(p)
            obs1 = self._obs(pose=(0.0, 0.0, 0.0), speed=0.10, stamp=1.0, leader=(leader_obs if role > 0 else None))
            obs2 = self._obs(pose=(0.01, -0.02, 0.01), speed=0.12, stamp=1.05, leader=(leader_obs if role > 0 else None))
            _, _, d1 = ctrl.step(obs1, self._ref(speed_limit=0.30), 0.05)
            _, _, d2 = ctrl.step(obs2, self._ref(speed_limit=0.30), 0.05)
            return d1, d2

        # Baseline full injection (mask=7)
        d_full = {r: run_role(r, 7) for r in (0, 1, 2)}

        # Case 1: disturb_role_mask=1 (leader-only: role=0 active, role=1,2 strictly zero, theta_f bitwise identical)
        for r in (0, 1, 2):
            d1, d2 = run_role(r, 1)
            f1, f2 = d_full[r]
            self.assertEqual(d1['theta_f'], f1['theta_f'])
            self.assertEqual(d2['theta_f'], f2['theta_f'])
            if r == 0:
                self.assertEqual(d1['disturb_x'], f1['disturb_x'])
                self.assertEqual(d1['disturb_y'], f1['disturb_y'])
                self.assertEqual(d2['disturb_x'], f2['disturb_x'])
                self.assertEqual(d2['disturb_y'], f2['disturb_y'])
                self.assertAlmostEqual(math.hypot(d2['disturb_x'], d2['disturb_y']), 0.08, places=12)
            else:
                self.assertEqual((d1['disturb_x'], d1['disturb_y']), (0.0, 0.0))
                self.assertEqual((d2['disturb_x'], d2['disturb_y']), (0.0, 0.0))

        # Case 2: disturb_role_mask=6 (followers-only: role=0 strictly zero, role=1,2 keep 120/240 deg phase & bitwise theta_f)
        for r in (0, 1, 2):
            d1, d2 = run_role(r, 6)
            f1, f2 = d_full[r]
            self.assertEqual(d1['theta_f'], f1['theta_f'])
            self.assertEqual(d2['theta_f'], f2['theta_f'])
            if r == 0:
                self.assertEqual((d1['disturb_x'], d1['disturb_y']), (0.0, 0.0))
                self.assertEqual((d2['disturb_x'], d2['disturb_y']), (0.0, 0.0))
            else:
                self.assertEqual(d1['disturb_x'], f1['disturb_x'])
                self.assertEqual(d1['disturb_y'], f1['disturb_y'])
                self.assertEqual(d2['disturb_x'], f2['disturb_x'])
                self.assertEqual(d2['disturb_y'], f2['disturb_y'])
                expected_ang = 2.0 * math.pi * 0.25 * 0.05 + r * (2.0 * math.pi / 3.0)
                self.assertAlmostEqual(d2['disturb_x'], 0.08 * math.sin(expected_ang), places=12)
                self.assertAlmostEqual(d2['disturb_y'], 0.08 * math.cos(expected_ang), places=12)

    def test_slot_yaw_rate_mode_backward_compat_10hz_zoh_and_reset(self):
        import numpy as np
        from k7_control.core import wrap
        from k7_control.dd_common import eval_follower_target

        # 1. Manifest parameter validation & default=0
        spec = plugins.catalog()['dd_hismc']
        self.assertEqual(spec['parameters']['slot_yaw_rate_mode']['default'], 0)
        for valid_mode in (0, 1):
            checked = plugins.check_params(spec, dict(slot_yaw_rate_mode=valid_mode))
            self.assertEqual(checked['slot_yaw_rate_mode'], valid_mode)
        with self.assertRaises(ValueError):
            plugins.check_params(spec, dict(slot_yaw_rate_mode=2))
        with self.assertRaises(ValueError):
            plugins.check_params(spec, dict(slot_yaw_rate_mode=-1))

        # 2. Sequence of 10 Hz leader snapshots with 20 Hz ZOH duplicates and large phi_dot (verifying zero clipping/filtering)
        lc = 0.25
        gap, lat = 0.9, 0.5
        snaps = [
            # (stamp, pose, speed, yaw_rate)
            (10.00, (1.00, 0.00, 0.10), 0.15, 0.05),
            (10.00, (1.00, 0.00, 0.10), 0.15, 0.05),  # ZOH repeat of first snapshot
            (10.10, (1.015, 0.002, 0.11), 0.15, 0.45),  # 0.10 s jump with strong yaw_rate change -> large |phi_dot|
            (10.10, (10.0, 0.0, 0.11), 0.15, 0.45),  # ZOH repeat (same stamp): must hold previous phi_dot & dt_l
            (10.22, (1.033, 0.005, 0.15), 0.15, -0.35),  # non-uniform dt_l = 0.12 s, large opposite jump (no clipping)
            (10.32, (1.034, 0.005, 0.15), 0.005, 0.0),  # low slot_speed <= 0.02 -> fallback to lw
            (10.42, (1.049, 0.007, 0.16), 0.15, 0.10),  # prev_slot_speed <= 0.02 -> still fallback to lw
            (10.52, (1.064, 0.009, 0.18), 0.15, 0.25),  # both > 0.02 -> active backward diff again
        ]

        def make_leader(snap):
            st, pose, lv, lw = snap
            return dict(
                stamp=st, pose=pose, speed=lv, yaw_rate=lw,
                accel=(0.01, -0.02), slot=(gap, lat), event_seq=1, tx_reason=1,
            )

        def slot_vel_yaw(snap):
            _, (_, _, lyaw), lv, lw = snap
            c, s = math.cos(lyaw), math.sin(lyaw)
            sv = np.array([(lv - lw * lat) * c + lw * gap * s, (lv - lw * lat) * s - lw * gap * c], dtype=float)
            sp = float(np.linalg.norm(sv))
            sy = math.atan2(sv[1], sv[0]) if sp > 0.02 else lyaw
            return sv, sp, sy

        # 3. Verify mode=0 bitwise identity against legacy call (no hist/mode)
        hist0 = {}
        hist1 = {}
        ref = self._ref(speed_limit=0.30)
        for idx, snap in enumerate(snaps):
            obs = self._obs(pose=(0.0, 0.0, 0.0), speed=0.10, stamp=snap[0], leader=make_leader(snap))
            xi_leg, u_leg, v_leg = eval_follower_target(obs, ref, lc, 1)
            diag0 = {}
            xi_m0, u_m0, v_m0 = eval_follower_target(obs, ref, lc, 1, slot_yaw_rate_mode=0, leader_hist=hist0, diag=diag0)
            self.assertTrue(np.array_equal(xi_m0, xi_leg))
            self.assertTrue(np.array_equal(u_m0, u_leg))
            self.assertEqual(v_m0, v_leg)

            diag1 = {}
            xi_m1, u_m1, v_m1 = eval_follower_target(obs, ref, lc, 1, slot_yaw_rate_mode=1, leader_hist=hist1, diag=diag1)
            # pc_des is bitwise identical across modes
            self.assertTrue(np.array_equal(xi_m1[:2], xi_leg[:2]))
            self.assertEqual(v_m1, v_leg)
            # Mode 0 records identical phi_dot_10hz diagnostic while keeping lw in vc_des
            self.assertEqual(diag0['phi_dot_10hz'], diag1['phi_dot_10hz'])
            self.assertEqual(diag0['slot_yaw_rate_used'], snap[3])
            self.assertEqual(diag1['slot_yaw_rate_used'], diag1['phi_dot_10hz'])

            if idx in (0, 1):
                self.assertEqual(diag1['leader_dt_s'], 0.0)
                self.assertEqual(diag1['phi_dot_10hz'], snap[3])
                self.assertTrue(np.array_equal(xi_m1, xi_leg))
            elif idx in (2, 3):
                sv_prev, _, sy_prev = slot_vel_yaw(snaps[0])
                sv_cur, sp_cur, sy_cur = slot_vel_yaw(snaps[2])
                dt_exp = 0.10
                exp_phi_dot = wrap(sy_cur - sy_prev) / dt_exp
                a_bwd = (sv_cur - sv_prev) / dt_exp
                exp_cross = (sv_cur[0] * a_bwd[1] - sv_cur[1] * a_bwd[0]) / (sp_cur ** 2)
                self.assertAlmostEqual(diag1['leader_dt_s'], dt_exp, places=12)
                self.assertAlmostEqual(diag1['phi_dot_10hz'], exp_phi_dot, places=12)
                self.assertAlmostEqual(diag1['phi_dot_cross_10hz'], exp_cross, places=12)
                self.assertAlmostEqual(diag1['lc_w_minus_phidot_10hz'], lc * (snap[3] - exp_phi_dot), places=12)
                # Confirm vc_des uses exact phi_dot (for idx=2)
                if idx == 2:
                    exp_vc = sv_cur + np.array([-lc * exp_phi_dot * math.sin(sy_cur), lc * exp_phi_dot * math.cos(sy_cur)])
                    self.assertTrue(np.allclose(xi_m1[2:], exp_vc, rtol=0.0, atol=1e-12))
            elif idx == 4:
                sv_prev, _, sy_prev = slot_vel_yaw(snaps[2])
                sv_cur, sp_cur, sy_cur = slot_vel_yaw(snaps[4])
                dt_exp = 0.12
                exp_phi_dot = wrap(sy_cur - sy_prev) / dt_exp
                self.assertGreater(abs(exp_phi_dot), 5.0)  # Large unclipped angular velocity
                self.assertAlmostEqual(diag1['leader_dt_s'], dt_exp, places=12)
                self.assertAlmostEqual(diag1['phi_dot_10hz'], exp_phi_dot, places=12)
            elif idx in (5, 6):
                # Low-speed fallback
                self.assertEqual(diag1['phi_dot_10hz'], snap[3])
                self.assertEqual(diag1['phi_dot_cross_10hz'], snap[3])
            elif idx == 7:
                sv_prev, _, sy_prev = slot_vel_yaw(snaps[6])
                sv_cur, _, sy_cur = slot_vel_yaw(snaps[7])
                exp_phi_dot = wrap(sy_cur - sy_prev) / 0.10
                self.assertAlmostEqual(diag1['phi_dot_10hz'], exp_phi_dot, places=12)

        # 4. End-to-end HismcController test: mode=0 vs mode=1, reset() clears leader_hist, stable debug CSV keys
        ctrl0 = plugins.implementation('dd_hismc')(dict(role=1, offset_mode=1, slot_yaw_rate_mode=0, disturb_amp=0.0))
        ctrl1 = plugins.implementation('dd_hismc')(dict(role=1, offset_mode=1, slot_yaw_rate_mode=1, disturb_amp=0.0))
        ctrl_l = plugins.implementation('dd_hismc')(dict(role=0, offset_mode=1, slot_yaw_rate_mode=1, disturb_amp=0.0))

        # Stopped tick keys must match leader and follower active tick keys exactly
        _, _, d_stop = ctrl1.step(self._obs(speed=0.0, leader=make_leader(snaps[0])), self._ref(speed_limit=0.0), 0.05)
        _, _, d_lead = ctrl_l.step(self._obs(speed=0.10), self._ref(speed_limit=0.30), 0.05)
        v0_a, w0_a, d0_a = ctrl0.step(self._obs(pose=(0.0, 0.0, 0.1), speed=0.10, leader=make_leader(snaps[0])), ref, 0.05)
        v1_a, w1_a, d1_a = ctrl1.step(self._obs(pose=(0.0, 0.0, 0.1), speed=0.10, leader=make_leader(snaps[0])), ref, 0.05)
        self.assertEqual(set(d_stop.keys()), set(d_lead.keys()))
        self.assertEqual(set(d_stop.keys()), set(d1_a.keys()))
        # First active step matches identically because phi_dot falls back to lw
        self.assertEqual((v0_a, w0_a), (v1_a, w1_a))
        # Second step with new 10 Hz snapshot produces different command under mode=1 vs mode=0
        v0_b, w0_b, d0_b = ctrl0.step(self._obs(pose=(0.01, 0.0, 0.1), speed=0.10, leader=make_leader(snaps[2])), ref, 0.05)
        v1_b, w1_b, d1_b = ctrl1.step(self._obs(pose=(0.01, 0.0, 0.1), speed=0.10, leader=make_leader(snaps[2])), ref, 0.05)
        self.assertNotAlmostEqual(d0_b['vc_des_y'], d1_b['vc_des_y'], places=6)
        self.assertTrue((v0_b != v1_b) or (w0_b != w1_b))

        # reset() clears leader_hist so first step after reset again has leader_dt_s == 0.0
        ctrl1.reset()
        self.assertEqual(ctrl1.leader_hist, {})
        _, _, d1_after_reset = ctrl1.step(self._obs(pose=(0.0, 0.0, 0.1), speed=0.10, leader=make_leader(snaps[2])), ref, 0.05)
        self.assertEqual(d1_after_reset['leader_dt_s'], 0.0)
        self.assertEqual(d1_after_reset['phi_dot_10hz'], snaps[2][3])

if __name__ == '__main__':
    unittest.main()
