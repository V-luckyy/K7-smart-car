"""Data-driven Hierarchical Integral Sliding-Mode Formation Controller plugin (Paper 2 revised)."""
from __future__ import annotations

import math
from pathlib import Path
import numpy as np

from k7_control.dd_common import (
    accel_to_diff_drive,
    eval_follower_target,
    eval_leader_reference,
    hand_state,
    load_gain_bundle,
)

_DEFAULT_K = np.array([
    [-1.4, 0.0, -2.0, 0.0],
    [0.0, -1.4, 0.0, -2.0],
], dtype=float)
_DEFAULT_B = np.array([
    [0.0, 0.0],
    [0.0, 0.0],
    [1.0, 0.0],
    [0.0, 1.0],
], dtype=float)
_DEFAULT_A = np.array([
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 0.0],
], dtype=float)


class HismcController:
    """Hierarchical data-driven controller matching IEEE_IoT_revised.tex Eqs. (8a),(8b),(22),(23),(35)."""

    def __init__(self, params: dict):
        self.p = dict(params)
        self.role = int(self.p.get('role', 0))
        self.lc = float(self.p.get('control_point', 0.25))
        self.enable_ff = bool(int(self.p.get('enable_ff', 1)))
        self.enable_ism = bool(int(self.p.get('enable_ism', 1)))
        self.eps_bl = float(self.p.get('boundary_layer', 0.05))
        self.eta = float(self.p.get('eta_margin', 0.02))
        self.theta_max = float(self.p.get('theta_max', 0.45))
        self.offset_mode = int(self.p.get('offset_mode', 1))
        self.slot_yaw_rate_mode = int(self.p.get('slot_yaw_rate_mode', 0))
        self.kinematic_rot_comp = bool(int(self.p.get('kinematic_rot_comp', 0)))
        self.slot_yaw_mode = int(self.p.get('slot_yaw_mode', 0))
        self.accel_limit = float(self.p.get('accel_limit', 0.60))
        self.disturb_amp = float(self.p.get('disturb_amp', 0.0))
        self.disturb_freq = float(self.p.get('disturb_freq', 0.25))
        self.disturb_t_start = float(self.p.get('disturb_t_start', 0.0))
        self.disturb_t_end = float(self.p.get('disturb_t_end', 10000.0))
        self.disturb_role_mask = int(self.p.get('disturb_role_mask', 7))
        self.anti_windup = bool(int(self.p.get('anti_windup', 1)))
        self.track = float(self.p.get('track', 0.329))
        self.wheel_limit = float(self.p.get('wheel_limit', 0.35))
        self.max_angular = float(self.p.get('max_angular', 1.2))

        bundle = load_gain_bundle(str(self.p.get('gain_file', '')), Path(__file__).parent / 'default_gains.json')
        agent_key = f'agent_{self.role}'
        agent_cfg = bundle.get('agents', {}).get(agent_key, {})

        self.K = np.array(agent_cfg.get('K', _DEFAULT_K), dtype=float)
        if self.K.shape != (2, 4):
            raise ValueError('invalid dd_hismc K dimensions')

        self.B_dd = np.array(bundle.get('B_dd', _DEFAULT_B), dtype=float)
        self.C_f = np.array(bundle.get('C_f', self.B_dd.T), dtype=float)
        self.xi = float(bundle.get('xi', 0.05))
        self.alpha_f = float(bundle.get('alpha_f', float(np.min(np.linalg.eigvalsh(self.B_dd.T @ self.B_dd))) - self.xi * float(np.linalg.norm(self.B_dd, 2))))
        if self.alpha_f <= 0.0:
            raise ValueError('dd_hismc Theorem 2 condition violated: alpha_f <= 0')
        norm_Bdd = float(np.linalg.norm(self.B_dd, 2))
        self.B_bar_f = float(bundle.get('B_bar_f', norm_Bdd * (norm_Bdd + self.xi)))
        self.gamma_bar_design = float(bundle.get('gamma_bar', 0.05))
        self.delta_R_lf = float(bundle.get('delta_R_lf', 0.0))
        self.M_hat = np.array(agent_cfg.get('M_hat', _DEFAULT_A + _DEFAULT_B @ self.K), dtype=float)
        self.G_f = np.array(agent_cfg.get('G_f', np.zeros((1, 4))), dtype=float)
        self.norm_Cf = float(np.linalg.norm(self.C_f, 2))
        self.reset()

    def reset(self):
        self.initialized = False
        self.elapsed = 0.0
        self.e0 = np.zeros(4, dtype=float)
        self.rhs_prev = np.zeros(4, dtype=float)
        self.int_Me = np.zeros(4, dtype=float)
        self.v_prev = 0.0
        self.w_prev = 0.0
        self.leader_hist = {}

    def _disturbance(self) -> np.ndarray:
        if (self.disturb_role_mask & (1 << self.role)) == 0:
            return np.zeros(2, dtype=float)
        if self.disturb_amp <= 0.0 or not (self.disturb_t_start <= self.elapsed <= self.disturb_t_end):
            return np.zeros(2, dtype=float)
        # Role-dependent phase ensures non-zero relative disturbance d_lf = gamma_f - gamma_l.
        phase = self.role * (2.0 * math.pi / 3.0)
        ang = 2.0 * math.pi * self.disturb_freq * self.elapsed + phase
        return np.array([
            self.disturb_amp * math.sin(ang),
            self.disturb_amp * math.cos(ang),
        ], dtype=float)

    def step(self, observation: dict, reference: dict, dt: float):
        dt = max(1e-3, float(dt))
        speed_limit = float(reference.get('speed_limit', 0.0))
        pose = observation['pose']
        v_meas = float(observation.get('speed', 0.0))
        w_meas = float(observation.get('yaw_rate', 0.0))

        if speed_limit <= 1e-6:
            return 0.0, 0.0, {
                's_norm': 0.0,
                's_x': 0.0,
                's_y': 0.0,
                'theta_f': 0.0,
                'theta_clipped': 0,
                'u_ism_x': 0.0,
                'u_ism_y': 0.0,
                'u_l_ff_x': 0.0,
                'u_l_ff_y': 0.0,
                'disturb_x': 0.0,
                'disturb_y': 0.0,
                'offset_mode': self.offset_mode,
                'e_pos_m': 0.0,
                'e_vel_mps': 0.0,
                'ax_nom': 0.0,
                'ay_nom': 0.0,
                'sat_flag': 0,
                'leader_stamp': 0.0,
                'leader_v': 0.0,
                'leader_w': 0.0,
                'leader_yaw': 0.0,
                'leader_dt_s': 0.0,
                'slot_yaw': 0.0,
                'slot_yaw_rate_used': 0.0,
                'phi_dot_10hz': 0.0,
                'phi_dot_cross_10hz': 0.0,
                'lc_w_minus_phidot_10hz': 0.0,
                'vc_des_x': 0.0,
                'vc_des_y': 0.0,
            }

        xi = hand_state(pose, v_meas, w_meas, self.lc)
        is_follower = (self.role > 0) or ('leader' in observation and observation['leader'] is not None)
        target_diag = {
            'leader_stamp': 0.0,
            'leader_v': 0.0,
            'leader_w': 0.0,
            'leader_yaw': 0.0,
            'leader_dt_s': 0.0,
            'slot_yaw': 0.0,
            'slot_yaw_rate_used': 0.0,
            'phi_dot_10hz': 0.0,
            'phi_dot_cross_10hz': 0.0,
            'lc_w_minus_phidot_10hz': 0.0,
            'vc_des_x': 0.0,
            'vc_des_y': 0.0,
        }
        if is_follower:
            xi_des, u_ff, v_ref = eval_follower_target(
                observation,
                reference,
                self.lc,
                self.offset_mode,
                slot_yaw_rate_mode=self.slot_yaw_rate_mode,
                leader_hist=self.leader_hist,
                diag=target_diag,
                slot_yaw_mode=self.slot_yaw_mode,
            )
        else:
            xi_des, u_ff, v_ref = eval_leader_reference(observation, reference, self.lc)

        e_curr = xi - xi_des
        ff_term = u_ff if self.enable_ff else np.zeros(2, dtype=float)
        u_lin = ff_term + self.K @ e_curr

        if is_follower:
            delta_u_sat = np.zeros(2, dtype=float)
            if self.anti_windup:
                _, _, u_lin_eff, lin_sat = accel_to_diff_drive(
                    u_lin,
                    pose,
                    v_meas,
                    w_meas,
                    self.v_prev,
                    self.w_prev,
                    dt,
                    speed_limit,
                    v_ref,
                    self.lc,
                    self.track,
                    self.wheel_limit,
                    self.max_angular,
                    self.accel_limit,
                    rot_comp=self.kinematic_rot_comp,
                )
                if lin_sat != 0:
                    delta_u_sat = u_lin_eff - u_lin
            rhs_curr = self.M_hat @ e_curr + self.B_dd @ delta_u_sat
        else:
            rhs_curr = np.zeros(4, dtype=float)

        if not self.initialized:
            self.initialized = True
            self.elapsed = 0.0
            self.e0 = e_curr.copy()
            self.rhs_prev = rhs_curr.copy()
            self.int_Me = np.zeros(4, dtype=float)
        else:
            self.elapsed += dt
            if is_follower:
                # Trapezoidal integration of M_hat @ e_lf (+ known actuator saturation deficit when saturated)
                self.int_Me += 0.5 * dt * (self.rhs_prev + rhs_curr)
            self.rhs_prev = rhs_curr.copy()

        s_f = np.zeros(2, dtype=float)
        u_ism = np.zeros(2, dtype=float)
        theta_f = 0.0
        theta_clipped = 0

        if is_follower:
            # Eq. (22): s_f(t) = C_f (e_lf(t) - e_lf(0)) - C_f * int_0^t M_hat e_lf(tau) dtau
            s_f = self.C_f @ (e_curr - self.e0 - self.int_Me)
            if self.enable_ism:
                # Eq. (35): state-dependent switching gain lower bound
                gamma_eff = max(self.gamma_bar_design, self.disturb_amp)
                d_bar_lf = 2.0 * math.sqrt(2.0) * gamma_eff
                ge_norm = float(np.linalg.norm(self.G_f @ e_curr, 2))
                theta_raw = (self.B_bar_f * d_bar_lf + self.norm_Cf * self.delta_R_lf * ge_norm + self.eta) / self.alpha_f
                if theta_raw > self.theta_max:
                    theta_f = self.theta_max
                    theta_clipped = 1
                else:
                    theta_f = theta_raw
                ns = float(np.linalg.norm(s_f, 2))
                if ns > 1e-12:
                    if self.eps_bl > 0.0:
                        u_ism = -theta_f * (s_f / (ns + self.eps_bl))
                    else:
                        u_ism = -theta_f * (s_f / ns)

        # Nominal command broadcast to followers does NOT include unknown matched disturbance.
        u_nom = u_lin + u_ism
        gamma_inj = self._disturbance()
        u_exec = u_nom + gamma_inj

        v_out, w_out, u_applied, sat_flag = accel_to_diff_drive(
            u_exec,
            pose,
            v_meas,
            w_meas,
            self.v_prev,
            self.w_prev,
            dt,
            speed_limit,
            v_ref,
            self.lc,
            self.track,
            self.wheel_limit,
            self.max_angular,
            self.accel_limit,
            rot_comp=self.kinematic_rot_comp,
        )
        self.v_prev, self.w_prev = v_out, w_out

        # Clip nominal accel for clean leader broadcast (matching actuator bound without disturbance)
        un = float(np.linalg.norm(u_nom))
        u_nom_pub = u_nom * (self.accel_limit / un) if (un > self.accel_limit > 0.0) else u_nom

        debug = {
            's_norm': float(np.linalg.norm(s_f, 2)),
            's_x': float(s_f[0]),
            's_y': float(s_f[1]),
            'theta_f': float(theta_f),
            'theta_clipped': int(theta_clipped),
            'u_ism_x': float(u_ism[0]),
            'u_ism_y': float(u_ism[1]),
            'u_l_ff_x': float(ff_term[0]),
            'u_l_ff_y': float(ff_term[1]),
            'disturb_x': float(gamma_inj[0]),
            'disturb_y': float(gamma_inj[1]),
            'offset_mode': int(self.offset_mode),
            'e_pos_m': float(np.linalg.norm(e_curr[:2])),
            'e_vel_mps': float(np.linalg.norm(e_curr[2:])),
            'ax_nom': float(u_nom_pub[0]),
            'ay_nom': float(u_nom_pub[1]),
            'sat_flag': int(sat_flag),
            **target_diag,
        }
        return v_out, w_out, debug
