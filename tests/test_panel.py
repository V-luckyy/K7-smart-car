import base64
import http.client
import importlib.util
import threading
from pathlib import Path
import unittest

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
        import math
        for i in range(11):
            t=10+i/10
            # Leader faces +y; car2 stays 0.9 m behind with its positive leftward offset.
            for k,x,y in [('car2',-.5,t-10-.9),('car1',0,t-10),('car3',0,-1)]:
                if k!='car2' or i in (0,10):
                    e.sample(k,dict(stamp=t,x=x,y=y,yaw=math.pi/2))
        self.assertEqual(e.rows[0][1:3],[0.,0.])
        self.assertIsNone(e.rows[2][2]);self.assertEqual(e.rows[2][1],0.)

    def test_plugin_discovery_parameter_dispatch_and_parity(self):
        import math,tempfile,json
        from unittest.mock import patch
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
