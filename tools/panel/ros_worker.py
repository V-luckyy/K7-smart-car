"""One supervised ROS connection. This file also runs unchanged on the remote K7."""
import base64
import fcntl
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from k7_msgs.action import FollowLeader, FollowPath
from k7_msgs.msg import ControlReference, FleetState, AcceptedTrajectory
from k7_tasks.ref_path import INITIAL_FORMATION, target_slots, route_goal, schedule
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from std_srvs.srv import Trigger, SetBool
from k7_control.plugins import catalog, implementation
from k7_control.graph import snapshot
from k7_control.ros_utils import yaw


def emit(event,**fields):
    print('@K7 '+json.dumps(dict(event=event,**fields),allow_nan=False,separators=(',',':')),flush=True)


def goal_for(c,ns):
    return route_goal(ns,c['shape'],float(c['tuning'].get('cruise_speed',.1)),
                      c['tuning'].get('circle_radius',2.),c.get('points'))

def overview(tmp,points):
    # Gazebo cameras look along local +x. Fit the reference and initial column to the view.
    xy=np.array([[-1,0],[0,0]]+points); center=(xy.max(0)+xy.min(0))/2
    altitude=max(3.8,float(np.ptp(xy[:,0])+2)*.74,float(np.ptp(xy[:,1])+2)*1.28)
    world=ET.parse(Path(get_package_share_directory('k7_sim'))/'worlds/k7_empty.sdf')
    model=ET.fromstring('''<model name="panel_camera"><static>true</static><pose/>
<link name="mount"><sensor name="overview" type="camera"><always_on>true</always_on><update_rate>15</update_rate>
<topic>/panel/overview</topic><camera><horizontal_fov>1.25</horizontal_fov><image><width>864</width>
<height>486</height><format>R8G8B8</format></image><clip><near>0.1</near><far>250</far></clip>
</camera></sensor></link></model>''')
    model.find('pose').text=f'{center[0]} {center[1]} {altitude} 0 {math.pi/2} {-math.pi/2}'
    world.find('world').append(model)
    path=Path(tmp)/'panel.sdf'; world.write(path); return str(path)


class Bridge(Node):
    def __init__(self,c,peer,tmp):
        super().__init__('k7_panel_'+peer)
        self.c,self.sim,self.fleet=c,peer=='sim',c['task']=='formation'
        if self.sim: self.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
        self.holds={}; self.halted=False; self.stop_checks={}; self.release_checks={}
        self.status_time={}; self.stop_generation=0; self.reported={}
        self.proc=[]; self.log=Path(tmp)/'launch.log'
        self.cars=list(INITIAL_FORMATION) if self.sim and self.fleet else ['car1' if self.sim else peer]
        self.goal_clients,self.stops,self.data,self.offsets={},{},{},{}
        self.last_odom,self.last_frame,self.link,self.rest={},{},{},{}
        self.ready=self.started=self.done=False
        self.await_ref=self.seen_ref=False
        self.gate=None; self.frame_bridge=CvBridge()
        self.owned=False
        self.tmp=tmp; self.peer=peer
        self.trial_poses=None

    def setup(self):
        c=self.c
        t=c['tuning']
        # Only explicit controller overrides enter this run's config, including on physical cars.
        cfg_path=(Path(get_package_share_directory('k7_bringup'))/'config/robot.yaml'
                  if self.sim else Path.home()/'k7'/f'{self.peer}.yaml')
        cfg=yaml.safe_load(cfg_path.read_text())
        self.cfg=cfg
        cfg['panel_controllers']=c['controllers']
        for k in self.cars:
            alg=c['controllers']['follower' if self.fleet and k!='car1' else 'leader']
            if catalog().get(alg['id'],{}).get('version')!=alg['version']: raise ValueError(k+' 算法版本不匹配')
            implementation(alg['id'])
        if not self.sim:
            marker=Path.home()/'Code/K7_ros2/.k7-source'
            emit('version',fingerprint=marker.read_text().strip() if marker.exists() else 'legacy')
            cfg['controller_node'].update(alg['params'])
            cfg['task_manager']['control_point']=0. if catalog()[alg['id']]['reference_point']=='axle' else cfg['controller_node']['control_point']
        cfg['controller_node'].update({k:float(t[k]) for k in ('stanley_gain','soft_speed','max_steer','control_point') if k in t})
        if 'control_point' in t: cfg['task_manager']['control_point']=float(t['control_point'])
        if not self.sim:
            # One local panel owner per board. Reject launches already owned by another terminal.
            self.board_lock=open('/tmp/k7-panel-board.lock','a')
            fcntl.flock(self.board_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            end=time.monotonic()+1.5
            while time.monotonic()<end: rclpy.spin_once(self,timeout_sec=.1)
            if any(n in ('serial_bridge','task_manager') for n,_ in self.get_node_names_and_namespaces()):
                raise RuntimeError('已有车辆节点运行；请先按原流程停车并退出旧 launch')
            task=cfg['task_manager']
            if self.fleet and not task['formation_alignment_confirmed']: raise ValueError('请先实测并配置 fleet 坐标')
            if c['avoid'] and not cfg['stereo_obstacles']['calibration_confirmed']: raise ValueError('请先完成双目标定')
            if self.fleet and self.peer!='car1' and task.get('column_start_gap',-1)<0:
                task['column_start_gap']=INITIAL_FORMATION[self.peer][0]
            cfg['stereo_obstacles']['publish_depth']=c['avoid']
            self.offsets[self.peer]=[task[k] for k in ('fleet_x','fleet_y','fleet_yaw')] if self.fleet else [0,0,0]
            leader=not self.fleet or self.peer=='car1'
            args=['k7_bringup','robot.launch.py','namespace:='+self.peer,
                  'algorithm:='+alg['id'],'profile:='+('trajectory' if leader else 'formation'),
                  'test_mode:='+('none' if 'scan' in catalog()[alg['id']]['inputs'] else 'no_perception'),
                  'camera_preview:='+str(c['vision']).lower()]
            if self.fleet:
                args+=['publish_fleet:='+str(leader).lower(),'espnow_role:='+('leader' if leader else 'follower'),'vehicle_id:='+self.peer[-1]]
        else:
            for k in self.cars: self.offsets[k]=[-INITIAL_FORMATION[k][0],0,0]
            g=goal_for(c,'car1' if self.fleet else '')
            points=[[p.pose.position.x,p.pose.position.y] for p in g.path.poses]
            args=['k7_sim','sim.launch.py','world:='+overview(self.tmp,points),'layout:='+(c['layout'] if self.fleet else 'single'),
                  'rviz:=false','headless:=true']
            leader=t.get('leader_limit',.3); follower=t.get('follower_limit',.3) if self.fleet else leader
            args+=[f'car_speed_limits:={leader},{follower},{follower}',
                   'sim_wheel_limit:='+str(t.get('sim_wheel_limit',cfg['common']['wheel_limit']))]
            # Explicit zeros keep seed selection independent from each impairment switch.
            for k in ('link_delay_ms','link_jitter_ms','xy_noise_std_m','loss_pct','mass_pct','accel_pct'):
                args.append(f'{k}:={t.get(k,0)}')
            for k in ('random_seed','circle_radius','ring_radius','triangle_gap','triangle_half_width','column_spacing','cruise_speed'):
                if k in t: args.append(f'{k}:={t[k]}')
            if c.get('points'):
                route=Path(self.tmp)/'route.json'; route.write_text(json.dumps(c['points']))
                args.append('route_file:='+str(route))
            if self.fleet:
                args+=['start_task:=true','wait_for_start:=true','shape:='+('line' if c.get('points') else c['shape'])]
                self.gate=self.create_client(Trigger,'/sim/start_mission')
        path=Path(self.tmp)/'car.yaml'; path.write_text(yaml.safe_dump(cfg))
        args.append('config:='+str(path))
        self.spawn(['ros2','launch',*args]); self.owned=True
        if self.sim:
            self.spawn(['ros2','run','ros_gz_bridge','parameter_bridge','/panel/overview@sensor_msgs/msg/Image[gz.msgs.Image','--ros-args','-r','__node:=panel_overview_bridge'])
            self.watch_image('sim','overview','/panel/overview')
        for k in self.cars:
            ns='' if self.sim and not self.fleet else k
            prefix='/'+ns+'/' if ns else '/'
            d=self.data[k]={'task':'—','guard':'—','battery':None}; self.link[k]=0
            self.create_subscription(Odometry,prefix+'odom',lambda m,k=k:self.odom(k,m),qos_profile_sensor_data)
            for typ in ('task','control'):
                self.create_subscription(DiagnosticArray,prefix+typ+'/status',lambda m,k=k,t=typ:self.diag(k,t,m),5)
            self.create_subscription(Float32,prefix+'battery/voltage',lambda m,d=d:d.update(battery=round(m.data,2),battery_at=time.monotonic()) if math.isfinite(m.data) else None,5)
            self.create_subscription(TwistStamped,prefix+'cmd_vel',lambda m,d=d:d.update(cmd=[m.twist.linear.x,m.twist.angular.z],cmd_at=time.monotonic()),qos_profile_sensor_data)
            if self.fleet and not self.sim:
                self.create_subscription(FleetState,prefix+('fleet/state' if k=='car1' else 'fleet/leader_state'),
                                         lambda m,k=k:self.link.update({k:time.monotonic()}),1)
            if c['vision']: self.watch_image(k,'rgb',prefix+'camera/image_raw')
            if c['avoid']: self.watch_image(k,'depth',prefix+'camera/depth/image_raw')
            follow=self.fleet and k!='car1'
            if follow and not self.sim:
                self.create_subscription(ControlReference,prefix+'control/reference',self.reference_received,1)
            self.goal_clients[k]=ActionClient(self,FollowLeader if follow else FollowPath,prefix+'task/'+('follow_leader' if follow else 'follow_path'))
            self.holds[k]=self.create_client(SetBool,prefix+'control/hold')
            self.stops[k]=self.create_client(Trigger,prefix+'task/stop')
            if not follow:
                self.create_subscription(AcceptedTrajectory,prefix+'task/accepted_trajectory',lambda m,k=k:self.accepted_path(k,m),1)
                self.path=goal_for(c,ns)
                emit('reference',points=[self.xy(k,p.pose.position.x,p.pose.position.y) for p in self.path.path.poses])

    def accepted_path(self,k,m):
        if self.halted: return
        poses=m.path.poses
        emit('schedule',points=[self.xy(k,p.pose.position.x,p.pose.position.y) for p in poses],
             speeds=list(m.speeds),times=[p.header.stamp.sec+p.header.stamp.nanosec*1e-9 for p in poses])

    def reference_received(self,msg):
        if self.started and msg.path.poses: self.seen_ref=True

    def spawn(self,cmd):
        with self.log.open('ab') as out:
            self.proc.append(subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=out,stderr=out,start_new_session=True))

    def xy(self,k,x,y):
        ox,oy,h=self.offsets[k]; co,si=math.cos(h),math.sin(h)
        return [ox+co*x-si*y,oy+si*x+co*y]

    def odom(self,k,m):
        p=m.pose.pose.position; t=m.twist.twist
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if k not in self.offsets:return
        if not all(math.isfinite(v) for v in (p.x,p.y,t.linear.x,t.angular.z,yaw(m.pose.pose.orientation))) or abs(self.get_clock().now().nanoseconds*1e-9-stamp)>.5: return
        self.data[k].update(zip(('x','y'),self.xy(k,p.x,p.y)))
        self.data[k].update(stamp=stamp,yaw=yaw(m.pose.pose.orientation)+self.offsets[k][2],v=t.linear.x,w=t.angular.z); now=time.monotonic()
        if self.trial_poses is not None:
            if stamp-self.trial_stamp > .15:
                raise RuntimeError('标定里程计采样中断，请重做本轮')
            self.trial_poses.append([p.x,p.y,self.data[k]['yaw'],stamp])
            self.trial_stamp=stamp
        if abs(t.linear.x)>=.02 or abs(t.angular.z)>=.02 or now-self.last_odom.get(k,0)>.4:
            self.rest[k]=now
        self.last_odom[k]=now

    def diag(self,k,t,m):
        if not m.status: return
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if abs(self.get_clock().now().nanoseconds*1e-9-stamp)>2: return
        self.status_time[k,t]=stamp
        self.data[k][t+'_at']=time.monotonic()
        status=m.status[0]; vals={v.key:v.value for v in status.values}
        if t=='task':
            self.data[k]['task']=vals.get('state','—')
            if self.started and not self.halted and self.data[k]['task']=='FAULT': raise RuntimeError(k+'：'+status.message)
        else:
            self.data[k]['guard']=vals.get('source',vals.get('mode',vals.get('state',status.message or status.name)))
            if vals.get('held')=='True': self.data[k]['guard']='HOLD'

    def watch_image(self,k,kind,topic):
        # Gazebo sets the overview cadence; allow scheduling jitter at the receiver.
        interval=1/20 if kind=='overview' else (1/10 if self.sim else .25)
        def frame(m):
            key=(k,kind); now=time.monotonic()
            if now-self.last_frame.get(key,0)<interval: return
            self.last_frame[key]=now
            if kind=='depth':
                a=self.frame_bridge.imgmsg_to_cv2(m,'32FC1')
                valid=np.isfinite(a)&(a>0)
                img=cv2.applyColorMap((255*(1-np.clip(np.where(valid,a,4),0,4)/4)).astype('uint8'),cv2.COLORMAP_TURBO)
                img[~valid]=0
            else:
                img=self.frame_bridge.imgmsg_to_cv2(m,'bgr8')
            if img.shape[1]>864: img=cv2.resize(img,(864,round(img.shape[0]*864/img.shape[1])),interpolation=cv2.INTER_AREA)
            ok,b=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,74])
            if ok: emit('frame',car=k,kind=kind,jpg=base64.b64encode(b).decode())
        self.create_subscription(Image,topic,frame,qos_profile_sensor_data)

    def begin(self):
        if self.started or not self.ready: return
        self.started=True
        if self.gate:
            self.pending=self.gate.call_async(Trigger.Request()); return
        k=self.cars[0]
        if not self.fleet or k=='car1':
            if 'step' in self.c:
                d=self.data[k]
                if time.monotonic()-self.last_odom[k]>.15 or time.monotonic()-self.rest[k]<.35:
                    raise RuntimeError('标定起点需要新鲜、静止的里程计')
                self.trial_poses=[[d['x'],d['y'],d['yaw'],d['stamp']]]
                self.trial_stamp=d['stamp']
            goal=self.path
            t=self.c['tuning']; limits=self.cfg['common']; guard=self.cfg['command_guard']
            limit=t.get('leader_limit',.3) if self.sim else (limits['wheel_limit'] if 'scan' in catalog()[self.c['controllers']['leader']['id']]['inputs'] else guard['test_speed_limit'])
            slots=target_slots(self.c['layout'],**{x:t[x] for x in ('ring_radius','triangle_gap','column_spacing','triangle_half_width') if x in t}) if self.fleet else {'car1':(0.,0.)}
            speed_limits={k:(t.get('follower_limit',.3) if self.sim else guard['test_speed_limit']) for k in slots};speed_limits['car1']=limit
            schedule(goal,self.get_clock().now().nanoseconds+500_000_000,slots,speed_limits,
                     t.get('sim_wheel_limit',limits['wheel_limit']),limits['track'],.14,.18,.18,guard['max_angular'])
        else:
            t=self.c['tuning']
            gap,lat=target_slots(self.c['layout'],**{key:t[key] for key in ('column_spacing','triangle_gap','triangle_half_width','ring_radius') if key in t})[k]
            goal=FollowLeader.Goal(leader_topic=f'/{k}/fleet/leader_state',gap=float(gap),lateral_offset=float(lat),max_speed=float(t.get('cruise_speed',.10)))
        self.pending=self.goal_clients[k].send_goal_async(goal)

    def halt(self,generation):
        self.trial_poses=None
        self.await_release=False;self.halted=True;self.started=self.done=self.await_ref=self.seen_ref=False
        self.pending=self.result=None; self.release_checks={}
        self.stop_generation=generation
        self.reported.clear()
        self.stop_epoch=self.get_clock().now().nanoseconds*1e-9
        now=time.monotonic()
        for k in self.cars:
            self.rest[k]=now
            self.stop_checks[k]=[self.holds[k].call_async(SetBool.Request(data=True)),self.stops[k].call_async(Trigger.Request())]

    def stopped_reason(self,k,now):
        if not all(f.done() and not f.exception() and f.result().success for f in self.stop_checks[k]): return '等待停车服务回执'
        if self.status_time.get((k,'control'),0)<=self.stop_epoch or self.data[k]['guard']!='HOLD':return '等待 guard 锁定'
        if self.status_time.get((k,'task'),0)<=self.stop_epoch or self.data[k]['task']!='IDLE':return '等待任务退出'
        if self.data[k].get('stamp',0)<=self.stop_epoch or now-self.last_odom.get(k,0)>.4 or now-self.rest[k]<.35:return '等待连续静止里程计'
        return ''

    def tick(self):
        now=time.monotonic()
        if self.halted:
            for k in self.cars:
                reason=self.stopped_reason(k,now)
                if self.release_checks: break
                if self.reported.get(k)!=reason or now-getattr(self,'brake_report_time',0)>1:
                    self.reported[k]=reason;emit('brake',car=k,generation=self.stop_generation,reason=reason)
            if now-getattr(self,'brake_report_time',0)>1:self.brake_report_time=now
            if getattr(self,'await_release',False) and (not self.gate or self.gate.service_is_ready()):
                self.await_release=False
                if all(not self.stopped_reason(k,now) for k in self.cars):
                    self.release_checks={k:h.call_async(SetBool.Request(data=False)) for k,h in self.holds.items()}
                else: emit('release_failed',text='车辆状态已变化，请重新确认停车',generation=self.stop_generation)
            if self.release_checks and all(f.done() for f in self.release_checks.values()):
                if not all(not f.exception() and f.result().success for f in self.release_checks.values()):raise RuntimeError('解除停车锁失败')
                self.release_checks={};self.halted=False;emit('released',generation=self.stop_generation)
        # A ROS launch process survives a crashed child. Report failures instead of hanging on "running".
        if any(p.poll() is not None for p in self.proc): raise RuntimeError('ROS 子进程退出，请检查 launch 日志')
        if self.gate:
            if not hasattr(self,'log_reader'): self.log_reader=self.log.open(errors='replace')
            for line in self.log_reader.readlines():
                if self.started and 'formation_mission-' in line and 'process has died' in line: raise RuntimeError('编队协调节点异常退出')
                if self.started and 'formation_mission-' in line and 'process has finished cleanly' in line: self.done=True
        if not self.ready and 'step' in self.c and (
                self.data[self.peer]['task']!='IDLE' or self.data[self.peer]['guard']!='0' or
                now-self.rest.get(self.peer,now)<.35):
            return
        if not self.ready and (not self.gate or self.gate.service_is_ready()) and all(
            now-self.last_odom.get(k,0)<1 and self.stops[k].service_is_ready() and self.goal_clients[k].server_is_ready()
            and (self.sim or not self.fleet or now-self.link[k]<1) for k in self.cars):
            self.ready=True; emit('ready')
        if self.started and any(now-self.last_odom.get(k,0)>3 for k in self.cars): raise RuntimeError('里程计中断')
        if (p:=getattr(self,'pending',None)) and p.done():
            result=p.result(); self.pending=None
            if not (result.success if self.gate else result.accepted): raise RuntimeError('任务请求被拒绝')
            if not self.gate: self.result=result.get_result_async()
            if self.fleet and self.peer in ('car2','car3'): self.await_ref=True
            else: emit('accepted')
        if self.await_ref and self.seen_ref:
            self.await_ref=False; emit('accepted')
        if (p:=getattr(self,'result',None)) and p.done():
            result=p.result().result; self.result=None
            if result.code!=0: raise RuntimeError(result.reason)
            self.done=True
        if self.done: emit('done'); self.done=False; self.started=False
        for k,d in self.data.items():
            if now-self.last_odom.get(k,0)<1:
                sample={key:value for key,value in d.items() if not key.endswith('_at')}
                sample['ages']={key[:-3]:round(now-value,3) for key,value in d.items() if key.endswith('_at')}
                sample['ages']['odom']=round(now-self.last_odom[k],3)
                emit('sample',car=k,**sample)

    def cleanup(self):
        self.started=False; confirmed=not self.owned or self.sim
        try:
            if self.owned and not self.sim:
                for d in self.data.values(): d['task']='等待停车确认'
                fs=[s.call_async(Trigger.Request()) for s in self.stops.values() if s.service_is_ready()]
                until=time.monotonic()+5
                while time.monotonic()<until:
                    rclpy.spin_once(self,timeout_sec=.1)
                    if fs and all(f.done() and f.result().success for f in fs) and all(
                        time.monotonic()-self.rest.get(k,time.monotonic())>.35 and d['task']=='IDLE' and time.monotonic()-self.last_odom.get(k,0)<.5 for k,d in self.data.items()):
                        confirmed=True; break
        finally:
            for p in self.proc:
                if p.poll() is None: os.killpg(p.pid,signal.SIGINT)
            for p in self.proc:
                try: p.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid,signal.SIGKILL); p.wait()
            if confirmed: emit('stopped',poses=self.trial_poses)


def main():
    init=json.loads(sys.stdin.readline())
    controls=queue.Queue()
    def listen():
        for line in sys.stdin: controls.put(json.loads(line))
        controls.put(None)
    threading.Thread(target=listen,daemon=True).start()
    rclpy.init(args=[])
    with tempfile.TemporaryDirectory(prefix='k7-panel-') as tmp:
        n=Bridge(init['setup'],init['peer'],tmp)
        try:
            n.setup(); ping=last=time.monotonic()
            while rclpy.ok():
                while not controls.empty():
                    msg=controls.get_nowait()
                    if msg is None: return
                    if 'halt' in msg: n.halt(msg['halt'])
                    elif 'release' in msg and n.halted and msg['release']==n.stop_generation:
                        n.await_release=True
                    elif msg.get('go') and not n.halted: n.begin()
                    elif 'graph' in msg:
                        try: emit('graph',car=msg['graph'],request=msg['request'],**snapshot(n,msg['graph'],n.sim and n.fleet))
                        except Exception as exc: emit('graph',car=msg['graph'],request=msg['request'],error=str(exc))
                    ping=time.monotonic()
                if time.monotonic()-ping>5: raise RuntimeError('面板心跳中断')
                rclpy.spin_once(n,timeout_sec=.04)
                if time.monotonic()-last>=.20:
                    n.tick(); last=time.monotonic()
        except Exception as exc:
            emit('error',text=str(exc))
            if n.log.exists(): print(n.log.read_text(errors='replace')[-2500:],file=sys.stderr)
        finally:
            n.cleanup(); n.destroy_node(); rclpy.try_shutdown()


if __name__=='__main__': main()
