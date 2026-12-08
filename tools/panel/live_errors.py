"""All axes in fleet metres at the axle; interpolation uses ROS stamps, never receipt time."""
from collections import deque
from bisect import bisect_left
from itertools import accumulate
import math
from k7_tasks.formation import LeaderTrail,time_sample
from k7_tasks.ref_path import target_slots
from k7_control.core import wrap

class Errors:
    def __init__(self,cars,c):
        self.buffers={k:deque(maxlen=32) for k in cars}
        self.slots=target_slots(c['layout'],**{k:v for k,v in c['tuning'].items() if k in ('column_spacing','triangle_gap','triangle_half_width','ring_radius')})
        self.rows=deque(maxlen=3000);self.times=[];self.next=None

    def plan(self,points,times,speeds):
        self.rows.clear();self.times=times if speeds else [];self.speeds=speeds
        self.points=points;self.arc=list(accumulate((math.dist(a,b) for a,b in zip(points,points[1:])),initial=0.))
        self.next=times[0] if speeds else None

    @staticmethod
    def pose(buf,t):
        i=bisect_left(buf,t,key=lambda p:p[0])
        if i<len(buf) and abs(buf[i][0]-t)<1e-7:return buf[i][1:]
        if not 0<i<len(buf):return None
        a,b=buf[i-1],buf[i]
        if b[0]-a[0]>.5:return None
        f=(t-a[0])/(b[0]-a[0])
        return a[1]+f*(b[1]-a[1]),a[2]+f*(b[2]-a[2]),a[3]+f*wrap(b[3]-a[3])

    def clock_gap(self,k):
        self.buffers[k].clear()
        if self.rows and any(x is not None for x in self.rows[-1][1:]):
            self.rows.append([self.rows[-1][0]]+[None]*len(self.buffers))

    def sample(self,k,m):
        if 'stamp' not in m:return
        buf=self.buffers[k];stamp=m['stamp']
        if buf and stamp<=buf[-1][0]:return
        buf.append((stamp,m['x'],m['y'],m['yaw']))
        if self.next is None or not self.buffers['car1']:return
        end=min(self.buffers['car1'][-1][0]-.25,self.times[-1])
        if end-self.next>1.2:
            self.rows.append([round(self.next-self.times[0],3)]+[None]*len(self.buffers))
            self.next=end
        while self.next<=end:
            t=self.next;self.next+=.2
            leader=self.pose(self.buffers['car1'],t)
            i,f,_,_=time_sample(self.times,self.speeds,self.arc,t)
            target=[a+f*(b-a) for a,b in zip(self.points[i],self.points[i+1])]
            row=[round(t-self.times[0],3)]
            for car,b in self.buffers.items():
                p=self.pose(b,t)
                xy=(target if car=='car1' else LeaderTrail.slot(leader[:2],leader[2],*self.slots[car])) if leader else None
                row.append(round(100*math.dist(xy,p[:2]),3) if p and xy else None)
            self.rows.append(row)
