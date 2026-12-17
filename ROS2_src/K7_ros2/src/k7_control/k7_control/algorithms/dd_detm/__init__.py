"""Data-driven Dynamic Event-Triggered Formation Controller plugin (Paper 1)."""
from __future__ import annotations

from pathlib import Path
import numpy as np

from k7_control.dd_common import (
    accel_to_diff_drive,
    eval_follower_target,
    eval_leader_reference,
    hand_state,
    load_gain_bundle,
)

# Conservative fallback gains for double-integrator hand-position when no offline bundle is provided.
_DEFAULT_K = np.array([
    [-1.4, 0.0, -2.0, 0.0],
    [0.0, -1.4, 0.0, -2.0],
], dtype=float)
_DEFAULT_W = np.diag([1.0, 1.0, 0.5, 0.5])


class DetmController:
    """Data-driven state-feedback formation controller with Time / SETM / DETM triggering."""

    def __init__(self, params: dict):
        self.p = dict(params)
        self.role = int(self.p.get('role', 0))
        self.trigger_mode = int(self.p.get('trigger_mode', 2))
        self.lc = float(self.p.get('control_point', 0.25))
        self.sigma_min = float(self.p.get('sigma_min', 0.10))
        self.sigma_max = float(self.p.get('sigma_max', 0.85))
        self.sigma_init = float(self.p.get('sigma_init', 0.40))
        self.sigma_static = float(self.p.get('sigma_static', 0.40))
        self.deadzone = float(self.p.get('deadzone_norm', 0.01))
        self.max_hold_s = float(self.p.get('max_hold_s', 0.50))
        self.accel_limit = float(self.p.get('accel_limit', 0.60))
        self.offset_mode = int(self.p.get('offset_mode', 1))
        self.enable_ref_ff = bool(int(self.p.get('enable_ref_ff', 1)))
        self.kinematic_rot_comp = bool(int(self.p.get('kinematic_rot_comp', 0)))
        self.slot_yaw_mode = int(self.p.get('slot_yaw_mode', 0))
        self.track = float(self.p.get('track', 0.329))
        self.wheel_limit = float(self.p.get('wheel_limit', 0.35))
        self.max_angular = float(self.p.get('max_angular', 1.2))

        bundle = load_gain_bundle(str(self.p.get('gain_file', '')), Path(__file__).parent / 'default_gains.json')
        agent_key = f'agent_{self.role}'
        agent_cfg = bundle.get('agents', {}).get(agent_key, bundle)
        self.K = np.array(agent_cfg.get('K', _DEFAULT_K), dtype=float)
        self.W = np.array(agent_cfg.get('W', _DEFAULT_W), dtype=float)
        if self.K.shape != (2, 4) or self.W.shape != (4, 4):
            raise ValueError('invalid dd_detm gain dimensions')
        self.reset()

    def reset(self):
        self.initialized = False
        self.e_tk = np.zeros(4, dtype=float)
        self.u_held = np.zeros(2, dtype=float)
        self.sigma = float(np.clip(self.sigma_init, self.sigma_min, self.sigma_max))
        self.hold_elapsed = 0.0
        self.v_prev = 0.0
        self.w_prev = 0.0
        self.trigger_count = 0

    def step(self, observation: dict, reference: dict, dt: float):
        dt = max(1e-3, float(dt))
        speed_limit = float(reference.get('speed_limit', 0.0))
        pose = observation['pose']
        v_meas = float(observation.get('speed', 0.0))
        w_meas = float(observation.get('yaw_rate', 0.0))

        # Keep controller armed at zero output prior to synchronized mission release.
        if speed_limit <= 1e-6:
            return 0.0, 0.0, {
                'triggered': 0,
                'trigger_mode': self.trigger_mode,
                'sigma': self.sigma,
                'delta_norm': 0.0,
                'e_tk_norm': 0.0,
                'eps_norm_diff': 0.0,
                'inter_event_s': 0.0,
                'e_pos_m': 0.0,
                'e_vel_mps': 0.0,
                'ax_nom': 0.0,
                'ay_nom': 0.0,
                'sat_flag': 0,
                'tx_reason': 0,
            }

        xi = hand_state(pose, v_meas, w_meas, self.lc)
        is_follower = (self.role > 0) or ('leader' in observation and observation['leader'] is not None)
        if is_follower:
            xi_des, u_ff, v_ref = eval_follower_target(observation, reference, self.lc, self.offset_mode, slot_yaw_mode=self.slot_yaw_mode)
        else:
            xi_des, u_ff, v_ref = eval_leader_reference(observation, reference, self.lc)

        e_curr = xi - xi_des
        ff_term = u_ff if self.enable_ref_ff else np.zeros(2, dtype=float)

        triggered = 0
        inter_event_s = 0.0
        tx_reason = 0

        if not self.initialized:
            self.initialized = True
            self.e_tk = e_curr.copy()
            self.u_held = self.K @ self.e_tk + ff_term
            self.hold_elapsed = 0.0
            self.trigger_count = 1
            triggered = 1
            tx_reason = 1
            delta = np.zeros(4, dtype=float)
            eps_diff = 0.0
        else:
            self.hold_elapsed += dt
            delta = e_curr - self.e_tk
            eps_diff = float(np.linalg.norm(e_curr) - np.linalg.norm(self.e_tk))

            if self.trigger_mode == 2:
                # Negative-feedback dynamic threshold: error growth lowers sigma (more frequent updates),
                # error decay raises sigma (fewer updates), projected onto [sigma_min, sigma_max].
                if eps_diff > 0.0:
                    d_sigma = -eps_diff * (self.sigma - self.sigma_min)
                else:
                    d_sigma = -eps_diff * (self.sigma_max - self.sigma)
                self.sigma = float(np.clip(self.sigma + 2.0 * dt * d_sigma, self.sigma_min, self.sigma_max))
                sigma_eff = self.sigma
            elif self.trigger_mode == 1:
                sigma_eff = self.sigma_static
                self.sigma = sigma_eff
            else:
                sigma_eff = 0.0
                self.sigma = 0.0

            lhs = float(delta @ self.W @ delta)
            rhs = sigma_eff * float(self.e_tk @ self.W @ self.e_tk) + self.deadzone ** 2

            if self.trigger_mode == 0:
                triggered = 1
                tx_reason = 1
            elif lhs > rhs:
                triggered = 1
                tx_reason = 1
            elif self.hold_elapsed >= self.max_hold_s:
                triggered = 1
                tx_reason = 2

            if triggered:
                inter_event_s = self.hold_elapsed
                self.e_tk = e_curr.copy()
                self.u_held = self.K @ self.e_tk + ff_term
                self.hold_elapsed = 0.0
                self.trigger_count += 1
                delta = np.zeros(4, dtype=float)

        v_out, w_out, u_applied, sat_flag = accel_to_diff_drive(
            self.u_held,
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

        debug = {
            'triggered': triggered,
            'trigger_mode': self.trigger_mode,
            'sigma': float(self.sigma),
            'delta_norm': float(np.linalg.norm(delta)),
            'e_tk_norm': float(np.linalg.norm(self.e_tk)),
            'eps_norm_diff': float(eps_diff),
            'inter_event_s': float(inter_event_s),
            'e_pos_m': float(np.linalg.norm(e_curr[:2])),
            'e_vel_mps': float(np.linalg.norm(e_curr[2:])),
            'ax_nom': float(u_applied[0]),
            'ay_nom': float(u_applied[1]),
            'sat_flag': int(sat_flag),
            'tx_reason': int(tx_reason),
        }
        return v_out, w_out, debug
