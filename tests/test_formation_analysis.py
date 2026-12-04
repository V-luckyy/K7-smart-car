"""Independent time- and frame-based checks for the offline position errors."""
import tempfile
import unittest
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from analyze_formation import analyze, read_odom


class AnalysisTests(unittest.TestCase):
    def test_stopped_leader_and_rotated_slots_on_staggered_clocks(self):
        # North-facing leader stays on the geometric path but misses its schedule.
        # For fixed slots, car2 is 0.5 m west / 0.9 m south, car3 the opposite side.
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'reference_car1.csv').write_text('start_stamp,speed,x,y\n10,0.1,0,0\n10,0.1,0,1\n')
            for car, ts, x, y in [('car1',[9,10,11,12,13],0,0),
                                  ('car2',[10.5,11.5,12.5],0,-.9),
                                  ('car3',[9.5,11.5,12.25],1.5,-.9)]:
                (d/f'odom_{car}.csv').write_text('stamp,x,y,yaw\n'+''.join(
                    f'{t},{x},{y},{np.pi/2}\n' for t in ts))
            analyze(d)
            values = np.loadtxt(d/'formation_errors.csv', delimiter=',', skiprows=1)
            np.testing.assert_allclose(values[:,:5], [[11,1,.25,0,0], [12,2,.25,0,0]], atol=1e-12)

    def test_column_scores_against_final_triangle_and_segment_interior(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'mission.json').write_text('{"layout":"triangle","transition_m":3}')
            (d/'reference_car1.csv').write_text('start_stamp,x,y\n2,0,0\n2,2,0\n')
            for car in ('car1','car2','car3'):
                (d/f'odom_{car}.csv').write_text('stamp,x,y,yaw\n2,0,0,0\n3,1,.25,0\n')
            analyze(d)
            rows = np.loadtxt(d/'formation_errors.csv', delimiter=',', skiprows=1)
            np.testing.assert_allclose(rows[:,2], [.25,np.hypot(.25,.25)])
            np.testing.assert_allclose(rows[:,3:5], [[np.hypot(.4,.5), np.hypot(.1,.5)]]*2)

            np.testing.assert_allclose(rows[:,5:7], [[.25,0],[1.25,0]])
            np.testing.assert_allclose(rows[:,7:], [[0,0,0],[.25,-.25,.25]])

    def test_world_poses_are_already_in_fleet_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'mission.json').write_text('{"layout":"triangle","transition_m":1}')
            (d/'reference_car1.csv').write_text('start_stamp,x,y\n0,0,0\n0,2,0\n')
            (d/'world.csv').write_text(
                'stamp,x1,y1,yaw1,x2,y2,yaw2,x3,y3,yaw3\n'
                '0,0,0,0,-.5,0,0,-1,0,0\n1,1,0,0,.1,.5,0,.1,-.5,0\n')
            analyze(d, world=True)
            rows = np.loadtxt(d/'world_formation_errors.csv', delimiter=',', skiprows=1)
            np.testing.assert_allclose(rows[0,3:5], [np.hypot(.4,.5),np.hypot(.1,.5)])
            np.testing.assert_allclose(rows[-1,3:5], 0, atol=1e-12)
            metrics = np.genfromtxt(d/'world_formation_summary.csv', delimiter=',', names=True)
            np.testing.assert_allclose(metrics['rms_m'], 0, atol=1e-12)

    def test_entire_fleet_late_but_formation_perfect(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'mission.json').write_text('{"layout":"column","transition_m":0}')
            (d/'reference_car1.csv').write_text(
                'start_stamp,t,s,x,y,yaw,speed\n10,0,0,0,0,0,0\n10,2,2,2,0,0,2\n10,4,4,4,0,0,0\n')
            (d/'world.csv').write_text(
                'stamp,x1,y1,yaw1,x2,y2,yaw2,x3,y3,yaw3\n'
                '10,0,0,0,-.5,0,0,-1,0,0\n11,.3,0,0,-.2,0,0,-.7,0,0\n')
            analyze(d, world=True)
            out = np.genfromtxt(d/'world_formation_errors.csv',delimiter=',',names=True)
            for car in ('car1','car2','car3'):
                np.testing.assert_allclose(out[car+'_error_m'], [0,.2], atol=1e-10)
                reconstructed = np.hypot(out[car+'_actual_x_m']-out[car+'_target_x_m'],
                                         out[car+'_actual_y_m']-out[car+'_target_y_m'])
                np.testing.assert_allclose(reconstructed, out[car+'_error_m'])
            self.assertFalse(any('slot' in key or 'cte' in key for key in out.dtype.names))
            summary = np.genfromtxt(d/'world_formation_summary.csv',delimiter=',',names=True,
                                    dtype=None,encoding='utf8')
            full = summary[summary['interval']=='full']
            np.testing.assert_array_equal(full['car'], ['car1','car2','car3'])
            np.testing.assert_allclose(full['max_m'], .2)
            np.testing.assert_allclose(full['peak_elapsed_s'], 1)

    def test_timed_triangle_uses_rotated_transition_at_planned_progress(self):
        # Northbound at 1 m/s: at halfway, the east/west offsets are half the final ones.
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'mission.json').write_text('{"layout":"triangle","transition_m":2}')
            (d/'reference_car1.csv').write_text(
                f'start_stamp,t,s,x,y,yaw,speed\n0,0,0,0,0,{np.pi/2},1\n0,2,2,0,2,{np.pi/2},1\n')
            (d/'world.csv').write_text(
                'stamp,x1,y1,yaw1,x2,y2,yaw2,x3,y3,yaw3\n'
                '0,0,0,0,0,-.5,0,0,-1,0\n1,0,0,0,-.25,.30,0,.25,.05,0\n'
                '2,0,2,0,-.5,1.10,0,.5,1.10,0\n')
            analyze(d, world=True)
            out = np.genfromtxt(d/'world_formation_errors.csv',delimiter=',',names=True)
            for i, expected in enumerate(([0,1,0], [0,0,0], [0,0,0]), 1):
                np.testing.assert_allclose(out[f'car{i}_error_m'], expected, atol=1e-12)

    def test_fixed_triangle_tracks_measured_leader_from_column_spawn(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'mission.json').write_text('{"layout":"triangle","target_policy":"fixed_leader_offset"}')
            (d/'reference_car1.csv').write_text(
                'start_stamp,t,s,x,y,yaw,speed\n0,0,0,0,0,0,1\n0,2,2,2,0,0,1\n')
            (d/'world.csv').write_text(
                'stamp,x1,y1,yaw1,x2,y2,yaw2,x3,y3,yaw3\n'
                '0,0,0,0,-.5,0,0,-1,0,0\n'
                f'1,0,1,{np.pi/2},-.5,.1,0,.5,.1,0\n')
            analyze(d, world=True)
            out = np.genfromtxt(d/'world_formation_errors.csv',delimiter=',',names=True)
            for i, expected in enumerate(([0,np.sqrt(2)], [np.hypot(.4,.5),0], [np.hypot(.1,.5),0]), 1):
                np.testing.assert_allclose(out[f'car{i}_error_m'], expected, atol=1e-12)

    def test_legacy_t_needs_origin(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/'odom.csv'
            p.write_text('t,x,y,yaw\n0,0,0,0\n1,0,0,0\n')
            with self.assertRaisesRegex(ValueError,'origins'):
                read_odom(p,None)
            np.testing.assert_equal(read_odom(p,17)[:,0], [17,18])
