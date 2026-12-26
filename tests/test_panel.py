import base64
import http.client
import importlib.util
import math
import tempfile
import threading
from pathlib import Path
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('panel', Path(__file__).resolve().parents[1]/'tools/panel/server.py')
panel = importlib.util.module_from_spec(spec)
spec.loader.exec_module(panel)


class PanelTests(unittest.TestCase):
    def setUp(self):
        self.c = dict(mode='real', task='formation', layout='triangle', shape='circle',
                      algorithm='stanley', vision=True, avoid=False,
                      ips={k:f'192.168.1.{i+10}' for i,k in enumerate(panel.CARS)})

    def test_supported_modes(self):
        self.assertEqual(panel.config(self.c)['ips'], self.c['ips'])
        for override in [dict(mode='sim', avoid=True, algorithm='apf_stanley'),
                         dict(avoid=True), dict(ips=dict.fromkeys(panel.CARS,'192.168.1.10'))]:
            with self.assertRaises(ValueError): panel.config({**self.c,**override})
        track = {**self.c, 'shape':'custom','task':'track','points':[[0,0],[1,.25]]}
        self.assertEqual(panel.config(track)['points'][1],[1,.25])
        for pts in ([[1,0],[2,0]], [[0,0],[0,0]], [[0,0],[float('nan'),1]]):
            with self.assertRaises(ValueError): panel.config({**track,'points':pts})

    def test_calibration_needs_explicit_start_and_confirmed_stop(self):
        c=panel.config(dict(self.c,task='calibration',step='right',batch=1,car='car3'))
        self.assertFalse(c['vision'] or c['avoid'])
        self.assertAlmostEqual(c['points'][-1][1],-1.2)
        self.assertEqual(c['tuning'],{'cruise_speed':.1})
        s=panel.Session(c)
        self.assertEqual(s.cars,('car3',))
        s.peers={'car3':None}
        sent=[]
        s.send=lambda k,m:sent.append((k,m))
        s.event('car3',{'event':'ready'})
        for confirm,trial in [(False,c['trial']),(True,'old')]:
            with self.assertRaises(ValueError):s.start(confirm,0,trial)
        self.assertEqual(sent,[])
        s.start(True,0,c['trial'])
        self.assertEqual(sent,[('car3',{'go':True})])
        with patch.object(panel.calibration,'record') as record:
            s.event('car3',{'event':'done'})
            record.assert_not_called()
            poses=[[0,0,0],[1,-1,-1.5]]
            s.event('car3',dict(event='stopped',poses=poses))
            record.assert_called_once_with(c,poses)
            s=panel.Session(c)
            s.stop()
            s.event('car3',dict(event='stopped',poses=poses))
            self.assertEqual(record.call_count,1)

    def test_calibration_fits_xy_and_keeps_check_independent(self):
        cal=panel.calibration
        with tempfile.TemporaryDirectory() as tmp, patch.object(cal,'ROOT',Path(tmp)):
            directory=cal.folder('car2','192.168.1.11',3)
            for step,turn in [('line',0.),('left',1.5),('right',-1.5),('check',1.)]:
                c=panel.config(dict(self.c,task='calibration',step=step,batch=3,car='car2'))
                poses=[[0.,0.,0.]]
                for i in range(100):
                    x,y,h=poses[-1]
                    mid=h+turn/200
                    poses.append([x+.02*math.cos(mid),y+.02*math.sin(mid),h+turn/100])
                cal.record(c,poses)
                report=cal.report(directory,{})
                row=report['rows'][step]
                left,right=(2-.329*turn/2)*.99,(2+.329*turn/2)*1.01
                yaw=(right-left)/.34
                r=(left+right)/(400*math.sin(yaw/200))
                xy=[r*math.sin(yaw),r*(1-math.cos(yaw))]
                if step=='check':xy[0]+=.05
                if step=='right':
                    with self.assertRaises(ValueError):
                        cal.report(directory,dict(step=step,id=row['id'],xy=[1,1]))
                report=cal.report(directory,dict(step=step,id=row['id'],xy=xy))
                if step in ('line','left'):self.assertFalse(report['result'])
            result=report['result']
            for actual,expected in zip(result['params'],[.99,1.01,.34]):
                self.assertAlmostEqual(actual,expected)
            self.assertAlmostEqual(result['errors']['check'],.05)
            self.assertNotIn('duration_s',row)
            checked=cal.report(directory,dict(step=step,id=row['id'],xy=xy,yaw_deg=math.degrees(yaw)+2))
            self.assertEqual(checked['result']['params'],result['params'])
            self.assertAlmostEqual(checked['result']['yaw_errors_deg']['check'],2.)
            line=checked['rows']['line']
            edit=dict(step='line',id=line['id'],xy=line['xy'])
            joint=cal.report(directory,dict(edit,yaw_deg=0.))
            self.assertNotEqual(joint['result']['params'],result['params'])
            self.assertIn('line',joint['result']['yaw_errors_deg'])
            distances=joint['result']['errors']
            self.assertAlmostEqual(joint['result']['rms'],
                                   math.sqrt(sum(distances[k]**2 for k in ('line','left','right'))/3))
            cleared=cal.report(directory,dict(edit,yaw_deg=None))
            self.assertEqual(cleared['result']['params'],result['params'])
            for angle in (float('nan'), 185, True):
                with self.assertRaises(ValueError):cal.report(directory,dict(edit,yaw_deg=angle))
            self.assertEqual(cal.report(cal.folder('car2','192.168.1.11',4),{})['rows'],{})
            cal.record(c,poses)
            with self.assertRaises(ValueError):cal.report(directory,dict(step=step,id=row['id'],xy=xy))
            self.assertNotIn('xy',cal.report(directory,{})['rows']['check'])

    def test_calibration_duration_excludes_idle_and_unwraps_yaw(self):
        cal=panel.calibration
        with tempfile.TemporaryDirectory() as tmp, patch.object(cal,'ROOT',Path(tmp)):
            c=panel.config(dict(self.c,task='calibration',step='left',batch=2,car='car1'))
            poses=[[0,0,3.1,0],[0,0,3.1,1],[0,0,-3.1,1.1],
                   [-.01,0,-3.1,1.2],[-.01,0,-3.1,3]]
            cal.record(c,poses)
            row=cal.report(cal.folder('car1',c['ips']['car1'],2),{})['rows']['left']
            self.assertAlmostEqual(row['duration_s'],.2)
            self.assertAlmostEqual(row['odom_yaw_deg'],math.degrees(2*math.pi-6.2))
            self.assertNotIn('yaw_deg',row)

    def test_only_active_parameters_are_accepted(self):
        sim={**self.c, 'mode':'sim'}
        for t in ({'loss_pct':101}, {'control_point':float('nan')}, {'random_seed':3.5},
                  {'cruise_speed':.5}, {'follower_limit':.6}, {'column_spacing':.7}):
            with self.subTest(t=t), self.assertRaises(ValueError):
                panel.config({**sim,'tuning':t})
        for c in (self.c, {**sim,'task':'track'}):
            with self.assertRaises(ValueError): panel.config({**c,'tuning':{'link_delay_ms':60}})
        self.assertEqual(panel.config({**sim,'tuning':{'link_delay_ms':60}})['tuning'], {'link_delay_ms':60})
        self.assertEqual(panel.config(self.c)['tuning'],{})

    def test_frame_stream_delivers_new_images_and_ends_on_stop(self):
        s=panel.Session(panel.config(self.c))
        def publish(payload):
            s.event('car1',dict(event='frame',car='car1',kind='rgb',jpg=base64.b64encode(payload)))
        publish(b'first')
        with panel.ThreadingHTTPServer(('127.0.0.1',0),panel.Handler) as srv:
            srv.session=s
            threading.Thread(target=srv.serve_forever,daemon=True).start()
            conn=http.client.HTTPConnection('127.0.0.1',srv.server_port,timeout=2)
            try:
                conn.request('GET','/stream/car1-rgb')
                with conn.getresponse() as r:
                    self.assertEqual(r.status,200)
                    for payload in (b'first',b'second'):
                        if payload==b'second': publish(payload)
                        self.assertEqual(r.readline().strip(),b'--k7frame')
                        self.assertEqual(r.readline().strip(),b'Content-Type: image/jpeg')
                        self.assertEqual(r.readline().strip(),b'Content-Length: %d'%len(payload))
                        self.assertEqual(r.readline(),b'\r\n')
                        self.assertEqual(r.read(len(payload)+2),payload+b'\r\n')
                    s.stop()
                    self.assertEqual(r.read(),b'--k7frame--\r\n')
            finally:
                s.stop(); conn.close(); srv.shutdown()

    def test_followers_before_leader_and_explicit_real_start(self):
        s=panel.Session(panel.config(self.c)); s.peers=dict.fromkeys(panel.CARS); sent=[]
        s.send=lambda k,m: sent.append((k,m))
        for car in panel.CARS: s.event(car,{'event':'ready'})
        with self.assertRaises(ValueError): s.start(False)
        self.assertEqual(sent,[])
        s.start(True)
        self.assertEqual([k for k,_ in sent],['car2','car3'])
        for car in ('car3','car2','car1'): s.event(car,{'event':'accepted'})
        self.assertEqual([k for k,_ in sent],['car2','car3','car1'])
        self.assertEqual(s.phase,'running')

    def test_late_start_and_disconnected_car_cannot_resume_fleet(self):
        s=panel.Session(panel.config(self.c));s.peers=dict.fromkeys(panel.CARS)
        sent=[]
        def send(k,m):
            if k=='car2':raise BrokenPipeError()
            sent.append((k,m))
        s.send=send;s.phase='starting';s.halt()
        for peer in panel.CARS:s.event(peer,dict(event='accepted'))
        self.assertEqual([k for k,_ in sent],['car1','car3'])
        self.assertIn('未确认',s.brakes['car2'])
        for k in ('car1','car3'):s.event(k,dict(event='brake',car=k,reason='',generation=s.generation))
        self.assertEqual(s.phase,'braking')
        with self.assertRaises(ValueError):s.start(True)
        s.halt()
        s.event('car2',dict(event='brake',car='car2',reason='',generation=s.generation-1))
        self.assertIn('未确认',s.brakes['car2'])
        s.phase='held'
        with self.assertRaisesRegex(ValueError,'重新发起'):s.start(True,s.generation-1)

    def test_error_at_axle_and_missing_sample(self):
        s=panel.Session(panel.config(self.c));e=s.metrics
        e.plan([(0,0),(0,1),(0,2)],[10,11,12],[1,1,1])
        for i in range(11):
            t=10+i/10
            # Leader faces +y; car2 stays 0.9 m behind with its positive leftward offset.
            for k,x,y in [('car2',-.5,t-10-.9),('car1',0,t-10),('car3',0,-1)]:
                if k!='car2' or i in (0,10):
                    e.sample(k,dict(stamp=t,x=x,y=y,yaw=math.pi/2))
        self.assertEqual(e.rows[0][1:3],[0.,0.])
        self.assertIsNone(e.rows[2][2]);self.assertEqual(e.rows[2][1],0.)

    def test_plugin_discovery_parameter_dispatch_and_parity(self):
        import json
        from k7_control import plugins
        from k7_control.core import stanley
        import k7_control.algorithms as packages
        import yaml
        cfg=yaml.safe_load((panel.WORKSPACE/'src/k7_bringup/config/robot.yaml').read_text())
        opts={**cfg['common'],**cfg['controller_node']}
        pts=[(0,0),(1,.1),(2,.4)]
        for name,angles,ranges in [('stanley',None,None),('apf_stanley',[0.,.5],[.6,math.inf])]:
            tracker=plugins.implementation(name)(opts);tracker.reset()
            obs=dict(pose=(0,0,0),speed=.1,angles=angles,ranges=ranges)
            self.assertEqual(tracker.step(obs,dict(path=pts,speed_limit=.1),.05),
                             stanley(pts,obs['pose'],.1,.1,angles,ranges,opts))
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)/'algorithms/test_tracker';folder.mkdir(parents=True)
            spec={**plugins.catalog()['stanley'],'reference_point':'axle','parameters':{}}
            (folder/'manifest.json').write_text(json.dumps(spec))
            (folder/'__init__.py').write_text('class Tracker:\n def __init__(self,p):pass\n def reset(self):pass\n def step(self,o,r,dt):return 0.,0.,{}\n')
            with patch.object(plugins,'__file__',str(Path(tmp)/'plugins.py')),patch.object(packages,'__path__',[str(folder.parent)]):
                s=panel.config({**self.c,'algorithm':'test_tracker'})
                self.assertEqual(s['controllers']['follower']['id'],'test_tracker')
                self.assertEqual(plugins.implementation('test_tracker')({}).step({}, {},.05)[:2],(0.,0.))
