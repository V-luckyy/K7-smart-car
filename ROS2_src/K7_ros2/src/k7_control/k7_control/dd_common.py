"""Shared forward-control-point kinematics and reference helpers for data-driven K7 plugins."""
from __future__ import annotations

import json
import math
from pathlib import Path
import numpy as np

from .core import _project_with_point, finite, limit_drive, wrap


def _pose_yaw(orientation) -> float:
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
    )


def hand_state(pose: tuple[float, float, float], v: float, w: float, lc: float) -> np.ndarray:
    """Map axle pose (x, y, yaw) and twist (v, w) to 4D forward-control-point state."""
    x, y, psi = pose
    c, s = math.cos(psi), math.sin(psi)
    px = x + lc * c
    py = y + lc * s
    vx = v * c - lc * w * s
    vy = v * s + lc * w * c
    return np.array([px, py, vx, vy], dtype=float)


def eval_leader_reference(obs: dict, ref: dict, lc: float) -> tuple[np.ndarray, np.ndarray, float]:
    """Compute desired 4D hand-point state, planar accel feedforward u_ref, and ref speed."""
    poses = ref.get('poses') or ()
    speeds = ref.get('speeds') or ()
    if len(poses) >= 2 and len(speeds) == len(poses):
        stamps = [p.header.stamp.sec + p.header.stamp.nanosec * 1e-9 for p in poses]
        if stamps[-1] > stamps[0] + 1e-9:
            t = float(obs.get('stamp', stamps[0]))
            t_clamped = max(stamps[0], min(stamps[-1], t))
            idx = 0
            for k in range(len(stamps) - 1):
                if stamps[k] <= t_clamped <= stamps[k + 1]:
                    idx = k
                    break
            else:
                idx = len(stamps) - 2
            seg_dt = max(stamps[idx + 1] - stamps[idx], 1e-6)
            frac = max(0.0, min(1.0, (t_clamped - stamps[idx]) / seg_dt))
            p0, p1 = poses[idx].pose, poses[idx + 1].pose
            x0, y0 = p0.position.x, p0.position.y
            x1, y1 = p1.position.x, p1.position.y
            psi0, psi1 = _pose_yaw(p0.orientation), _pose_yaw(p1.orientation)
            dpsi = wrap(psi1 - psi0)
            v0, v1 = float(speeds[idx]), float(speeds[idx + 1])

            v_ref = v0 + frac * (v1 - v0)
            a_t = (v1 - v0) / seg_dt
            # Constant-acceleration arc fraction along segment
            seg_len = math.hypot(x1 - x0, y1 - y0)
            if seg_len > 1e-6:
                dt_local = t_clamped - stamps[idx]
                ds = 0.5 * (v0 + v_ref) * dt_local
                s_frac = max(0.0, min(1.0, ds / seg_len))
            else:
                s_frac = frac
            x_ref = x0 + s_frac * (x1 - x0)
            y_ref = y0 + s_frac * (y1 - y0)
            psi_ref = wrap(psi0 + s_frac * dpsi)
            w_ref = dpsi / seg_dt

            c, s = math.cos(psi_ref), math.sin(psi_ref)
            xi_ref = hand_state((x_ref, y_ref, psi_ref), v_ref, w_ref, lc)
            ax_ref = a_t * c - v_ref * w_ref * s - lc * (w_ref ** 2) * c
            ay_ref = a_t * s + v_ref * w_ref * c - lc * (w_ref ** 2) * s
            return xi_ref, np.array([ax_ref, ay_ref], dtype=float), v_ref

    # Fallback for untimed paths (tests or legacy FollowPath without speeds)
    path = ref.get('path') or []
    x, y, psi = obs['pose']
    px, py = x + lc * math.cos(psi), y + lc * math.sin(psi)
    (_, _, heading, _, _), (proj_x, proj_y) = _project_with_point(path, px, py)
    v_ref = float(ref.get('speed_limit', 0.0))
    xi_ref = np.array([proj_x, proj_y, v_ref * math.cos(heading), v_ref * math.sin(heading)], dtype=float)
    return xi_ref, np.zeros(2, dtype=float), v_ref


def eval_follower_target(
    obs: dict,
    ref: dict,
    lc: float,
    offset_mode: int,
    slot_yaw_rate_mode: int = 0,
    leader_hist: dict | None = None,
    diag: dict | None = None,
    slot_yaw_mode: int = 0,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Compute desired 4D follower hand-point state, leader nominal accel u_l, and leader speed."""
    leader = obs.get('leader')
    if leader is not None:
        t_l = float(leader.get('stamp', 0.0))
        lx, ly, lyaw = leader['pose']
        lv = float(leader['speed'])
        lw = float(leader['yaw_rate'])
        gap, lat = leader['slot']
        if offset_mode == 1:
            # Body-rotated slot matching k7_tasks.formation.LeaderTrail.slot()
            c, s = math.cos(lyaw), math.sin(lyaw)
            slot_axle = np.array([lx - gap * c - lat * s, ly - gap * s + lat * c], dtype=float)
            slot_vel = np.array([
                (lv - lw * lat) * c + lw * gap * s,
                (lv - lw * lat) * s - lw * gap * c,
            ], dtype=float)
            slot_speed = float(np.linalg.norm(slot_vel))
            slot_yaw = math.atan2(slot_vel[1], slot_vel[0]) if slot_speed > 0.02 else lyaw
            if slot_yaw_mode == 1:
                path = ref.get('path') or []
                if len(path) >= 2:
                    try:
                        (p_dist, _, p_heading, _, _), _ = _project_with_point(
                            path, float(slot_axle[0]), float(slot_axle[1])
                        )
                        if finite(p_dist, p_heading) and p_dist < 0.25:
                            slot_yaw = float(p_heading)
                    except ValueError:
                        pass
            cs, ss = math.cos(slot_yaw), math.sin(slot_yaw)
            pc_des = slot_axle + np.array([lc * cs, lc * ss], dtype=float)

            # Unsmoothed backward finite difference of 10 Hz leader snapshot slot_vel / slot_yaw
            if leader_hist is None:
                phi_dot = lw
                phi_dot_cross = lw
                dt_l = 0.0
            elif 'stamp' not in leader_hist:
                phi_dot = lw
                phi_dot_cross = lw
                dt_l = 0.0
                leader_hist['stamp'] = t_l
                leader_hist['slot_vel'] = slot_vel.copy()
                leader_hist['slot_speed'] = slot_speed
                leader_hist['slot_yaw'] = slot_yaw
                leader_hist['phi_dot'] = phi_dot
                leader_hist['phi_dot_cross'] = phi_dot_cross
                leader_hist['dt_leader'] = dt_l
            else:
                prev_stamp = float(leader_hist['stamp'])
                if t_l > prev_stamp + 1e-6:
                    dt_l = t_l - prev_stamp
                    prev_slot_vel = leader_hist['slot_vel']
                    prev_slot_speed = float(leader_hist['slot_speed'])
                    prev_slot_yaw = float(leader_hist['slot_yaw'])
                    if slot_speed > 0.02 and prev_slot_speed > 0.02:
                        a_slot_bwd = (slot_vel - prev_slot_vel) / dt_l
                        phi_dot_cross = float(
                            (slot_vel[0] * a_slot_bwd[1] - slot_vel[1] * a_slot_bwd[0])
                            / max(slot_speed ** 2, 1e-12)
                        )
                        phi_dot_angle = float(wrap(slot_yaw - prev_slot_yaw) / dt_l)
                        phi_dot = phi_dot_angle
                    else:
                        phi_dot = lw
                        phi_dot_cross = lw
                    leader_hist['stamp'] = t_l
                    leader_hist['slot_vel'] = slot_vel.copy()
                    leader_hist['slot_speed'] = slot_speed
                    leader_hist['slot_yaw'] = slot_yaw
                    leader_hist['phi_dot'] = phi_dot
                    leader_hist['phi_dot_cross'] = phi_dot_cross
                    leader_hist['dt_leader'] = dt_l
                else:
                    phi_dot = float(leader_hist['phi_dot'])
                    phi_dot_cross = float(leader_hist['phi_dot_cross'])
                    dt_l = float(leader_hist['dt_leader'])

            if slot_yaw_rate_mode == 1:
                slot_yaw_rate_used = phi_dot
                vc_des = slot_vel + np.array([-lc * phi_dot * ss, lc * phi_dot * cs], dtype=float)
            else:
                slot_yaw_rate_used = lw
                vc_des = slot_vel + np.array([-lc * lw * ss, lc * lw * cs], dtype=float)
            xi_des = np.concatenate([pc_des, vc_des])
            if diag is not None:
                diag.update({
                    'leader_stamp': t_l,
                    'leader_v': lv,
                    'leader_w': lw,
                    'leader_yaw': float(lyaw),
                    'leader_dt_s': float(dt_l),
                    'slot_yaw': float(slot_yaw),
                    'slot_yaw_rate_used': float(slot_yaw_rate_used),
                    'phi_dot_10hz': float(phi_dot),
                    'phi_dot_cross_10hz': float(phi_dot_cross),
                    'lc_w_minus_phidot_10hz': float(lc * (lw - phi_dot)),
                    'vc_des_x': float(vc_des[0]),
                    'vc_des_y': float(vc_des[1]),
                })
        else:
            # Strict inertial constant offset (Ah_fl = 0)
            xi_l = hand_state((lx, ly, lyaw), lv, lw, lc)
            off_p = np.array([-gap, lat], dtype=float)
            off_v = np.zeros(2, dtype=float)
            xi_des = xi_l + np.concatenate([off_p, off_v])
            if diag is not None:
                diag.update({
                    'leader_stamp': t_l,
                    'leader_v': lv,
                    'leader_w': lw,
                    'leader_yaw': float(lyaw),
                    'leader_dt_s': 0.0,
                    'slot_yaw': float(lyaw),
                    'slot_yaw_rate_used': lw,
                    'phi_dot_10hz': lw,
                    'phi_dot_cross_10hz': lw,
                    'lc_w_minus_phidot_10hz': 0.0,
                    'vc_des_x': float(xi_des[2]),
                    'vc_des_y': float(xi_des[3]),
                })
        accel = leader.get('accel')
        u_l = np.array(accel, dtype=float) if accel is not None else np.zeros(2, dtype=float)
        return xi_des, u_l, lv

    # Fallback when leader_state is unavailable (e.g. unit test using path only)
    if diag is not None:
        diag.update({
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
        })
    return eval_leader_reference(obs, ref, lc)


def accel_to_diff_drive(
    u_accel: np.ndarray,
    pose: tuple[float, float, float],
    v_meas: float,
    w_meas: float,
    v_prev_cmd: float,
    w_prev_cmd: float,
    dt: float,
    speed_limit: float,
    v_ref: float,
    lc: float,
    track: float,
    wheel_limit: float,
    max_angular: float,
    accel_limit: float,
    blend: float = 0.25,
    rot_comp: bool = False,
) -> tuple[float, float, np.ndarray, int]:
    """Integrate clipped planar acceleration into forward-only differential-drive (v, w)."""
    sat_flag = 0
    u_norm = float(np.linalg.norm(u_accel))
    if u_norm > accel_limit > 0.0:
        u_clipped = u_accel * (accel_limit / u_norm)
        sat_flag |= 1
    else:
        u_clipped = u_accel.copy()

    psi = pose[2]
    c, s = math.cos(psi), math.sin(psi)
    v_base = (1.0 - blend) * v_meas + blend * v_prev_cmd
    w_base = (1.0 - blend) * w_meas + blend * w_prev_cmd
    if rot_comp:
        # Exact body-frame hand-point acceleration inverse:
        # a_par = dv/dt - lc * w^2, a_perp = lc * dw/dt + v * w
        a_par = float(c * u_clipped[0] + s * u_clipped[1])
        a_perp = float(-s * u_clipped[0] + c * u_clipped[1])
        v_raw = float(v_base + (a_par + lc * (w_base ** 2)) * dt)
        w_raw = float(w_base + ((a_perp - v_base * w_base) / lc) * dt)
    else:
        vc_meas = np.array([v_meas * c - lc * w_meas * s, v_meas * s + lc * w_meas * c], dtype=float)
        vc_prev = np.array([v_prev_cmd * c - lc * w_prev_cmd * s, v_prev_cmd * s + lc * w_prev_cmd * c], dtype=float)
        vc_base = (1.0 - blend) * vc_meas + blend * vc_prev
        vc_cmd = vc_base + u_clipped * dt
        v_raw = float(c * vc_cmd[0] + s * vc_cmd[1])
        w_raw = float((-s * vc_cmd[0] + c * vc_cmd[1]) / lc)

    # Prevent forward_only wheel clamp from zeroing angular correction or blocking synchronized departure.
    v_floor = min(0.015, speed_limit) if speed_limit > 1e-4 else 0.0
    if v_raw < v_floor:
        v_raw = v_floor
        sat_flag |= 2
    if v_raw > speed_limit:
        v_raw = speed_limit
        sat_flag |= 4
    if abs(w_raw) > max_angular:
        w_raw = max(-max_angular, min(max_angular, w_raw))
        sat_flag |= 8

    v_out, w_out = limit_drive(v_raw, w_raw, track, wheel_limit, True)
    if v_out > speed_limit:
        scale = speed_limit / v_out
        v_out *= scale
        w_out *= scale
        sat_flag |= 4
    if not finite(v_out, w_out):
        return 0.0, 0.0, np.zeros(2, dtype=float), sat_flag | 16
    if rot_comp:
        dv_eff = (v_out - v_base) / dt
        dw_eff = (w_out - w_base) / dt
        a_par_eff = dv_eff - lc * (w_base ** 2)
        a_perp_eff = lc * dw_eff + v_base * w_base
        u_effective = np.array([
            c * a_par_eff - s * a_perp_eff,
            s * a_par_eff + c * a_perp_eff,
        ], dtype=float)
    else:
        vc_out = np.array([v_out * c - lc * w_out * s, v_out * s + lc * w_out * c], dtype=float)
        u_effective = (vc_out - vc_base) / dt
    return float(v_out), float(w_out), u_effective, sat_flag


def load_gain_bundle(gain_file: str, default_path: Path | None = None) -> dict:
    """Load JSON gain bundle if provided and readable; otherwise return empty dict."""
    for candidate in (gain_file, str(default_path) if default_path is not None else ''):
        if candidate:
            p = Path(candidate)
            if p.is_file():
                return json.loads(p.read_text(encoding='utf-8'))
    return {}
