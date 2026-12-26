#!/usr/bin/env python3
"""Loopback-only dashboard. ROS runs in a child (simulation) or over SSH (K7)."""
import argparse
import base64
from collections import deque
import json
import math
import os
from pathlib import Path
import re
import queue
import secrets
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from maintenance import WORKSPACE, Deployment, targets, graph, pending_versions
import calibration
try:
    from k7_control.plugins import catalog, check_params
except ImportError:
    sys.path.insert(0,str(WORKSPACE/'src/k7_control'))
    from k7_control.plugins import catalog, check_params
try:
    from k7_tasks.formation import LeaderTrail
except ImportError: sys.path.insert(0,str(WORKSPACE/'src/k7_tasks'))
from live_errors import Errors
CARS = ('car1', 'car2', 'car3')
TOKEN = secrets.token_urlsafe(24)
PARAMETERS = json.loads((HERE/'parameters.json').read_text())


def config(data):
    trial = data.get('task') == 'calibration'
    if trial:
        car, step, batch = data['car'], data['step'], data['batch']
        data = dict(mode='real', task='track', layout='column', shape='custom',
                    vision=False, avoid=False, algorithm='stanley', ips=data['ips'],
                    points=calibration.route(step), tuning={'cruise_speed':.10})
    choices = dict(mode=('sim', 'real'), task=('formation', 'track'), layout=('column', 'triangle', 'ring'),
                   shape=('line', 'circle', 'figure8', 'spiral', 'custom'), algorithm=catalog())
    c = {k: data[k] for k in choices}
    if any(c[k] not in v for k, v in choices.items()):
        raise ValueError('任务配置无效')
    for k in ('vision', 'avoid'):
        if type(data[k]) is not bool:
            raise ValueError('无效的视觉选项')
        c[k] = data[k]
    specs=catalog()
    c['controllers']={}
    for role in (('leader','follower') if c['task']=='formation' else ('leader',)):
        a=data.get('controllers',{}).get(role) or data.get('controllers',{}).get('leader') or dict(id=c['algorithm'])
        spec=specs[a['id']]
        if c['mode'] not in spec['environments'] or role not in spec['roles'] or ('scan' in spec['inputs'] and not c['avoid']) or set(spec['inputs'])-{'scan','odom'}:
            raise ValueError(role+'：算法与实验模式或感知设置不匹配')
        c['controllers'][role]=dict(id=a['id'],version=spec['version'],params=check_params(spec,a.get('params',{})))
    c['algorithm']=c['controllers']['leader']['id']
    if c['avoid'] != any('scan' in specs[a['id']]['inputs'] for a in c['controllers'].values()) or c['avoid'] and (not c['vision'] or c['mode'] == 'sim'):
        raise ValueError('APF 需要实车双目视觉')
    if c['shape'] == 'custom':
        pts = data['points']
        if (not isinstance(pts, list) or not 2 <= len(pts) <= 512 or
            any(not isinstance(p, list) or len(p) != 2 or any(type(x) not in (int,float) or
                not math.isfinite(x) or abs(x)>100 for x in p) for p in pts) or
            math.dist(pts[0], (0,0)) > .001 or any(math.dist(a,b)<1e-5 for a,b in zip(pts,pts[1:]))):
            raise ValueError('自定义路径：2–512 个不同的连续点，从 (0,0) 起步，单位米，坐标范围 ±100 m')
        c['points'] = pts
    if c['mode'] == 'real':
        cars = CARS if c['task'] == 'formation' else (car if trial else 'car1',)
        c['ips'] = targets({k:data['ips'][k] for k in cars})
        if trial:
            calibration.folder(car, c['ips'][car], batch)
            c.update(car=car,step=step,batch=batch,trial=secrets.token_hex(8))
    groups = {'motion','stanley'}
    if c['shape']=='circle': groups.add('circle')
    if c['task']=='formation': groups.add(c['layout'])
    if c['mode']=='sim':
        groups.update(('sim_speed','dynamics','seed'))
        if c['task']=='formation': groups.update(('sim_fleet','delay','packet'))
    tuning = data.get('tuning', {})
    if not isinstance(tuning, dict): raise ValueError('参数格式错误')
    for key,value in tuning.items():
        if key not in PARAMETERS or PARAMETERS[key][0] not in groups:
            raise ValueError('当前模式不支持参数：'+key)
        _,label,unit,low,high,_ = PARAMETERS[key]
        if type(value) not in (int,float) or not low<=value<=high or (key=='random_seed' and type(value)!=int):
            raise ValueError(f'{label}范围：{low}–{high} {unit}')
    if c['mode']=='sim':
        v=tuning.get('leader_limit',.3)
        follower=tuning.get('follower_limit',.3) if c['task']=='formation' else v
        if tuning.get('cruise_speed',.1)>v or max(v,follower)>tuning.get('sim_wheel_limit',.35):
            raise ValueError('巡航速度须 ≤ 主车上限，逐车上限须 ≤ 单轮上限')
    c['tuning']=tuning
    return c


def wifi():
    try:
        if shutil.which('netsh.exe'):
            raw = subprocess.check_output(['netsh.exe','wlan','show','interfaces'],timeout=4)
            for enc in ('utf-8','gb18030','cp850'):
                try:
                    match = re.search(r'^\s*SSID\s*:\s*(.+)$', raw.decode(enc), re.M)
                    if match:
                        return match[1].strip()
                except UnicodeError:
                    continue
        elif shutil.which('nmcli'):
            out = subprocess.check_output(['nmcli','-t','--escape','no','-f','ACTIVE,SSID','dev','wifi','list','--rescan','no'],
                                         text=True, timeout=4, env={**os.environ,'LC_ALL':'C'})
            return next((x[4:] for x in out.splitlines() if x.startswith('yes:')), None)
    except (OSError, subprocess.SubprocessError):
        pass
    return None


class Session:
    def __init__(self, c):
        self.c, self.phase, self.note = c, 'connecting', '等待 ROS 节点和里程计'
        self.cars = CARS if c['task']=='formation' else (c.get('car','car1'),)
        self.calibration_done = False
        self.peers, self.ready, self.accepted, self.stopped = {}, set(), set(), set()
        self.telemetry, self.images, self.ref = {}, {}, []
        self.trails = {k:deque(maxlen=3000) for k in self.cars}
        self.last_view = self.started = time.monotonic()
        self.lock = threading.RLock()
        self.frame_ready = threading.Condition(self.lock)
        self.ending = False
        self.failures = []
        self.generation=0; self.brakes={}; self.released=set();self.versions={};self.graphs={}
        self.metrics=Errors(self.cars,c)
        self.graph_ready=threading.Condition(self.lock);self.outboxes={};self.pending_graphs=set()
        self.source = (HERE/'ros_worker.py').read_text()

    def connect(self):
        with self.lock:
            try:
                for car in (self.cars if self.c['mode']=='real' else ('sim',)):
                    if car == 'sim':
                        cmd = [sys.executable, '-u', str(HERE/'ros_worker.py')]
                    else:
                        cmd = ['ssh','-T','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
                               '-o','ConnectTimeout=5','-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2']
                        key = Path.home()/'.ssh/codex_kickpi_ed25519'
                        if key.exists(): cmd += ['-i', str(key)]
                        program = ('source /opt/ros/jazzy/setup.bash && source "$HOME/Code/K7_ros2/install/setup.bash" && '
                                   f'export ROS_DOMAIN_ID={70+int(car[-1])} && exec python3 -u -c '+shlex.quote(self.source))
                        cmd += ['kickpi@'+self.c['ips'][car], 'bash -c '+shlex.quote(program)]
                    env = os.environ.copy()
                    if car == 'sim':
                        env.update(ROS_DOMAIN_ID=os.environ.get('K7_PANEL_DOMAIN','85'),
                                   GZ_PARTITION='k7_panel_'+secrets.token_hex(8), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
                    p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                         env=env, text=True, encoding='utf-8', errors='replace', start_new_session=True)
                    self.peers[car] = p
                    self.outboxes[car]=queue.Queue()
                    threading.Thread(target=self.writer,args=(car,p),daemon=True).start()
                    self.send(car, {'setup':self.c,'peer':car})
                    threading.Thread(target=self.read, args=(car,p),daemon=True).start()
                    threading.Thread(target=self.stderr,args=(car,p),daemon=True).start()
            except Exception as exc:
                self.stop(str(exc))
            threading.Thread(target=self.monitor, daemon=True).start()

    def stderr(self, car, p):
        for line in p.stderr:
            if line.strip():
                print(f'[{car}] {line.rstrip()}', file=sys.stderr, flush=True)
                with self.lock:
                    self.last_error = line.strip()[-300:]

    def send(self, car, msg):
        if self.peers[car].poll() is not None:raise BrokenPipeError(car+' 连接已退出')
        q=self.outboxes[car]
        if msg.get('ping') and not q.empty():return
        q.put((self.generation,msg))

    def writer(self,car,p):
        # Each board has its own writer; an SSH backpressure stall cannot block another brake.
        q=self.outboxes[car]
        try:
            while True:
                generation,msg=q.get()
                if msg is None:break
                if ('go' in msg or 'release' in msg) and generation!=self.generation:continue
                p.stdin.write(json.dumps(msg)+'\n');p.stdin.flush()
        except (OSError,ValueError):pass
        finally:
            try:p.stdin.close()
            except OSError:pass

    def read(self, car, p):
        try:
            for line in p.stdout:
                if not line.startswith('@K7 '): continue
                msg = json.loads(line[4:])
                with self.lock:
                    self.event(car,msg)
        except (ValueError,OSError) as exc:
            self.stop(str(exc))
        finally:
            with self.lock:
                if not self.ending:
                    if self.phase in ('starting','running','rearming','braking','held'):
                        self.peer_lost(car,'连接中断')
                    else:self.stop(f'{car} 连接结束：'+getattr(self,'last_error','请检查 SSH、ROS 环境及面板终端'))

    def peer_lost(self,peer,reason):
        if self.phase not in ('braking','held'):self.halt()
        for k in (self.cars if peer=='sim' else [peer]):self.brakes[k]='未确认：'+reason
        self.phase='braking'

    def event(self, car, m):
        typ = m['event']
        if typ=='sample':
            k = m['car']
            self.telemetry[k] = dict(m, received=time.monotonic())
            if self.phase in ('starting','running') and 'step' not in self.c:
                if self.c['mode']=='sim' or abs(m.get('stamp',0)-time.time())<.5:self.metrics.sample(k,m)
                else:self.metrics.clock_gap(k)
            p = [m['x'],m['y']]
            if not self.trails[k] or math.dist(self.trails[k][-1],p)>.008:
                self.trails[k].append(p)
        elif typ=='frame':
            with self.frame_ready:
                self.images[m['car']+'-'+m['kind']] = (time.monotonic(),base64.b64decode(m['jpg']))
                self.frame_ready.notify_all()
        elif typ=='graph':
            if m['request'] not in self.pending_graphs:return
            self.graphs[m['request']]=m
            self.graph_ready.notify_all()
        elif typ=='version':self.versions[car]=m['fingerprint']
        elif typ=='schedule' and self.phase in ('starting','running'):
            self.metrics.plan(m['points'],m['times'],m['speeds']);self.ref=m['points']
        elif typ=='brake' and m['generation']==self.generation and self.phase in ('braking','held'):
            self.brakes[m['car']]='未确认：'+m['reason'] if m['reason'] else '已静止'
            self.phase='held' if all(self.brakes.get(k)=='已静止' for k in self.cars) else 'braking'
        elif typ=='released' and self.phase=='rearming' and m['generation']==self.generation:
            self.released.add(car)
            if self.released==set(self.peers): self.launch_go()
        elif typ=='release_failed' and self.phase=='rearming':
            self.halt();self.note=m['text']
        elif typ=='reference':
            self.ref = m['points']
        elif typ=='stopped':
            if self.calibration_done and not self.failures:
                if m.get('poses'):
                    calibration.record(self.c, m['poses'])
                else:
                    self.failures.append('缺少本轮里程计，请重做')
            self.stopped.add(car)
        elif typ=='error':
            if 'step' in self.c:
                self.stop(m['text'])
            elif self.phase in ('starting','running','rearming','braking','held'):
                self.peer_lost(car,m['text'])
            else:self.stop(car+'：'+m['text'])
        elif not self.ending:
            if typ=='ready':
                self.ready.add(car)
                if self.phase=='connecting' and self.ready==set(self.peers):
                    if len(set(self.versions.values()))>1:self.stop('三车活动源码版本不一致');return
                    self.phase,self.note='ready','已连接，可开始任务'
            if typ=='accepted' and self.phase=='starting':
                self.accepted.add(car)
                if self.c['mode']=='real' and self.c['task']=='formation' and self.accepted=={'car2','car3'}:
                    self.send('car1',{'go':True})
                if self.accepted==set(self.peers):
                    self.phase,self.note='running','任务已受理'
            if typ=='done' and self.phase in ('starting','running'):
                self.calibration_done = 'step' in self.c
                self.stop('' if car in ('sim',self.cars[0]) else f'{car} 提前结束跟随', complete=True)

    def start(self, confirm, generation=None, trial=None):
        with self.lock:
            if 'step' in self.c and (trial!=self.c['trial'] or self.phase=='held'):
                raise ValueError('请在实车标定页重新准备本轮')
            if generation is not None and generation!=self.generation:raise ValueError('停车状态已改变，请重新发起新任务')
            if self.phase not in ('ready','held'): raise ValueError('请先连接并等待车辆就绪')
            if self.c['mode']=='real' and confirm is not True: raise ValueError('请确认实车起步')
            if self.phase=='held':
                if self.ready!=set(self.peers):raise ValueError('车辆仍在初始化')
                if any(time.monotonic()-self.telemetry.get(k,{}).get('received',0)>1 for k in self.cars):raise ValueError('等待新鲜里程计')
                if len(set(self.versions.values()))>1: raise ValueError('板端版本不一致')
                self.phase='rearming';self.started=time.monotonic();self.released.clear()
                for k in self.peers:self.send(k,{'release':self.generation})
                return
            self.launch_go()

    def launch_go(self):
        self.accepted.clear();self.brakes.clear()
        self.metrics=Errors(self.cars,self.c)
        self.phase,self.note,self.started='starting','正在下发任务',time.monotonic()
        for k in self.peers:
            if k=='car1' and len(self.peers)>1: continue
            self.send(k,{'go':True})

    def halt(self):
        with self.lock:
            if self.ending or self.phase in ('idle','error'):raise ValueError('无活动实验')
            self.generation+=1;self.phase='braking';self.note='全队停车，保持监控'
            self.brakes=dict.fromkeys(self.cars,'停车请求已发出')
            for peer in self.peers:
                try:self.send(peer,{'halt':self.generation})
                except OSError:
                    for k in (self.cars if peer=='sim' else [peer]):self.brakes[k]='未确认：通信中断'

    def inspect(self,k):
        req=secrets.token_hex(6)
        with self.graph_ready:
            self.pending_graphs.add(req)
            try:
                self.send('sim' if self.c['mode']=='sim' else k,{'graph':k,'request':req})
                if not self.graph_ready.wait_for(lambda:req in self.graphs,timeout=5):raise ValueError('ROS 巡检超时')
                return self.graphs.pop(req)
            finally:self.pending_graphs.discard(req)

    def stop(self, error='', complete=False):
        with self.lock:
            if error and error not in self.failures: self.failures.append(error)
            if self.ending: return
            self.ending,self.phase=True,'stopping'
            self.frame_ready.notify_all()
            self.note=error or ('任务完成，正在收车' if complete else '正在停止任务并断开')
            self.stop_time=time.monotonic()
            self.generation+=1
            for q in self.outboxes.values():q.put((self.generation,None))

    def monitor(self):
        while True:
            time.sleep(.5)
            with self.lock:
                now=time.monotonic()
                if self.ending:
                    if all(p.poll() is not None for p in self.peers.values()):
                        missing=set(self.peers)-self.stopped
                        if missing and self.c['mode']=='real':
                            self.failures.append('未收到停车确认：'+', '.join(sorted(missing)))
                        self.phase='error' if self.failures else 'idle'
                        self.note='；'.join(self.failures) if self.failures else '已结束本次实验'
                        return
                    if now-self.stop_time>18:
                        for p in self.peers.values():
                            if p.poll() is None: p.kill()
                    continue
                if now-self.last_view>12 or self.phase in ('connecting','starting','rearming') and now-self.started>90:
                    self.stop('面板连接或任务准备超时')
                    continue
                if self.phase in ('held','braking'):
                    for k in self.cars:
                        if self.brakes.get(k)=='已静止' and now-self.telemetry.get(k,{}).get('received',0)>1:
                            self.brakes[k]='未确认：里程计中断';self.phase='braking'
                for k in self.peers:
                    try: self.send(k,{'ping':True})
                    except OSError:
                        self.peer_lost(k,'通信中断')

    def view(self):
        with self.lock:
            self.last_view=time.monotonic()
            return dict(phase=self.phase,generation=self.generation,note=self.note,ref=self.ref, config=self.c,brakes=dict(self.brakes),errors=list(self.metrics.rows),
                        cars={k:{**self.telemetry.get(k,{}),'trail':list(self.trails[k]),
                                 'age':round(time.monotonic()-self.telemetry[k]['received'],2) if k in self.telemetry else None} for k in self.cars},
                        frames={k:round(v[0],2) for k,v in self.images.items() if self.last_view-v[0]<4})


class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args): pass

    def reply(self,status,content,mime='application/json; charset=utf-8'):
        if isinstance(content,dict): content=json.dumps(content,allow_nan=False).encode()
        self.send_response(status); self.send_header('Content-Type',mime); self.send_header('Content-Length',str(len(content)))
        self.send_header('Cache-Control','no-store'); self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('X-Frame-Options','DENY'); self.end_headers()
        try: self.wfile.write(content)
        except (BrokenPipeError,ConnectionResetError): pass

    def allowed(self):
        return self.headers.get('Host') in {f'{h}:{self.server.server_port}' for h in ('127.0.0.1','localhost')}

    def stream(self, s, key):
        with s.lock:
            frame=s.images.get(key)
            if s.ending or not frame or time.monotonic()-frame[0]>=4:
                return self.reply(404,{})
        self.send_response(200)
        self.send_header('Content-Type','multipart/x-mixed-replace; boundary=k7frame')
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        # A slow viewer skips intermediate frames and never holds the ROS session lock during I/O.
        sent=None
        self.connection.settimeout(4)
        try:
            while True:
                with s.frame_ready:
                    changed=s.frame_ready.wait_for(lambda:s.ending or s.images[key][0]!=sent,timeout=4)
                    if s.ending or not changed: break
                    sent,jpg=s.images[key]
                self.wfile.write(b'--k7frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n'%len(jpg)+jpg+b'\r\n')
            self.wfile.write(b'--k7frame--\r\n')
        except (BrokenPipeError,ConnectionResetError,TimeoutError):
            pass

    def do_GET(self):
        if not self.allowed(): return self.reply(403,{})
        path=self.path.split('?')[0]
        if path=='/algorithms':return self.reply(200,catalog())
        if path=='/source':
            import tempfile
            from maintenance import archive
            with tempfile.TemporaryDirectory() as tmp:
                return self.reply(200,dict(path=str(WORKSPACE),digest=archive(Path(tmp)/'source.tar')))
        if path=='/deployment':
            d=self.server.deployment
            return self.reply(200,d.view() if d else dict(path=str(WORKSPACE),active=False,cars={},phase='待部署'))
        if path=='/parameters': return self.reply(200,PARAMETERS)
        if path=='/plan': return self.reply(200,calibration.PLAN)
        if path in ('/','/panel.css','/panel.js','/operations.js','/calibration.js'):
            file={'/':'index.html'}.get(path,path[1:])
            return self.reply(200,(HERE/file).read_bytes(),{'html':'text/html; charset=utf-8','css':'text/css','js':'text/javascript'}[file.split('.')[-1]])
        s=self.server.session
        if path=='/state':
            return self.reply(200,dict(token=TOKEN,wifi=self.server.wifi,**(s.view() if s else dict(phase='idle',note='选择任务后连接',cars={},ref=[],frames={}))))
        if path.startswith('/stream/') and s:
            return self.stream(s,path[8:])
        if path.startswith('/frame/') and s:
            with s.lock:
                frame=s.images.get(path[7:])
                if frame and time.monotonic()-frame[0]<4: return self.reply(200,frame[1],'image/jpeg')
        self.reply(404,{})

    def do_POST(self):
        if not self.allowed() or self.headers.get('X-K7-Token')!=TOKEN or self.headers.get('Origin')!='http://'+self.headers['Host']:
            return self.reply(403,{'error':'仅接受本地面板操作'})
        try:
            n=int(self.headers.get('Content-Length','0'))
            if not 0<n<=40000: raise ValueError('请求长度无效')
            data=json.loads(self.rfile.read(n))
            if self.path=='/inspect':
                k=data['car']
                if k not in CARS:raise ValueError('车辆无效')
                s=self.server.session
                if s and s.phase not in ('idle','error'):
                    if k not in s.cars:raise ValueError('当前实验未连接该车')
                    result=s.inspect(k)
                else:result=graph(k,targets({k:data['ip']})[k])
                return self.reply(200,result)
            with self.server.lock:
                s=self.server.session
                active=s and s.phase not in ('idle','error')
                dep=self.server.deployment
                if self.path=='/calibration':
                    car=data['car']
                    ip=targets({car:data['ip']})[car]
                    directory=calibration.folder(car,ip,data['batch'])
                    return self.reply(200,calibration.report(directory,data))
                if self.path=='/deploy':
                    if active or dep and dep.active:raise ValueError('请先结束实验或等待部署完成')
                    dep=Deployment(data['ips']);self.server.deployment=dep
                    threading.Thread(target=dep.run,daemon=True).start()
                elif self.path=='/connect':
                    if dep and dep.active:raise ValueError('请等待部署结束')
                    if s and s.phase not in ('idle','error'): raise ValueError('请先结束当前连接')
                    c=config(data)
                    if c['mode']=='real' and pending_versions().intersection(c['ips'].values()):raise ValueError('板端版本待确认，请重新部署')
                    s=Session(c); self.server.session=s; s.connect()
                elif self.path=='/halt' and s:s.halt()
                elif self.path=='/start' and s: s.start(data.get('confirm'),int(data['generation']),data.get('trial'))
                elif self.path=='/stop' and s: s.stop()
                else: raise ValueError('没有活动连接')
            self.reply(200,{'ok':True})
        except (KeyError,ValueError,OSError,TypeError,AttributeError,subprocess.TimeoutExpired) as exc:
            self.reply(400,{'error':str(exc)})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8768)
    args=parser.parse_args()
    srv=ThreadingHTTPServer(('127.0.0.1',args.port),Handler)
    srv.deployment=None
    srv.session,srv.lock,srv.wifi=None,threading.Lock(),None
    def network():
        while True:
            srv.wifi=wifi()
            time.sleep(15)
    threading.Thread(target=network,daemon=True).start()
    print(f'K7 实验面板：http://127.0.0.1:{srv.server_port}',flush=True)
    signal.signal(signal.SIGTERM,lambda *_:sys.exit(0))
    try: srv.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        if srv.session and srv.session.phase not in ('idle','error'):
            srv.session.stop()
            for p in srv.session.peers.values():
                try: p.wait(timeout=18)
                except subprocess.TimeoutExpired: p.kill()
        srv.server_close()


if __name__=='__main__': main()
