"""Loopback-only viewer. All parts of one packet refer to the same capture."""
from collections import OrderedDict, namedtuple
import io
import json
import secrets
import socket
import struct
import threading
import time
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np

from realtime_depth import STATE, STOP, PreviewHandler, cloud_lock, ply_bytes

Frame = namedtuple('Frame', 'seq ts jpeg status raw rect color xyz valid')
ready = threading.Condition(STATE['lock'])
assets = {}
camera = {}
held = OrderedDict()


def configure(root, engine):
    for name, mime in [('index.html','text/html'),('view.js','text/javascript'),('view.css','text/css')]:
        assets['/'+name] = (mime+'; charset=utf-8', (root/name).read_bytes())
    p = engine.projections[0]
    camera.update(w=engine.size[0], h=engine.size[1], near=engine.settings.near_m,
                  far=engine.settings.far_m, disparities=engine.disparities,
                  projection=[float(p[i,j]) for i,j in ((0,0),(1,1),(0,2),(1,2),(0,3),(1,3))])


def post_frame(seq, captured, jpg, status, raw, rect, color, xyz, valid):
    frame = Frame(seq, captured, jpg, status, raw, rect, color, xyz, valid)
    with ready:
        STATE.update(jpeg=jpg, sequence=seq, updated=captured, status=status, frame=frame,
                     cloud=(seq,xyz,valid,rect) if status['published_valid_pixels'] else None)
        ready.notify_all()


def fresh(frame):
    return frame is not None and time.monotonic()-frame.ts < STATE['stale_s']


def packet(frame, step, token):
    # Lossless metric Z, invalid values remain NaN. Send only the aligned RGB samples.
    # Optical X,Y are recovered in the browser from the same projection as StereoDepth.
    s = frame.status
    if not s['published_valid_pixels']:
        step = 0
    header = dict(camera, seq=frame.seq, jpeg=len(frame.jpeg), step=step, hold=token,
                  status=s['status'], points=s['published_valid_pixels'], performance=s['performance'],
                  coverage=s['roi_coverage'], distance=s['roi_median_m'],
                  age_ms=round((time.monotonic()-frame.ts)*1000))
    data = json.dumps(header, allow_nan=False, separators=(',',':')).encode()
    parts = [struct.pack('<I',len(data)),data,frame.jpeg]
    if step:
        parts += [frame.xyz[::step,::step,2].astype('<f4',copy=False).tobytes(),
                  frame.rect[::step,::step,::-1].tobytes()]
    return b''.join(parts)


class Viewer(PreviewHandler):
    def setup(self):
        super().setup()
        self.connection.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        self.connection.settimeout(5)

    def reply(self, data, mime, name=None):
        self.send_response(200)
        self.send_header('Content-Type',mime)
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Length',str(len(data)))
        if name:
            self.send_header('Content-Disposition','attachment; filename="'+name+'"')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        try:
            path, _, query = self.path.partition('?')
            args = parse_qs(query)
            if path in ('/', '/align'):
                path = '/index.html'
            if path in assets:
                mime, data = assets[path]
                return self.reply(data,mime)
            if path == '/frame':
                return self.next_frame(args)
            if path in ('/raw.png','/depth.png','/depth_m.npy','/full.ply'):
                return self.download(path,args.get('hold',[''])[0])
            if path == '/favicon.ico':
                self.send_response(204)
                self.end_headers()
                return
            super().do_GET()
        except (ConnectionError,TimeoutError):
            pass

    def next_frame(self,args):
        try:
            after = int(args.get('after',['-1'])[0])
            step = int(args.get('step',['0'])[0])
            if step not in (0,2,3,4,5):
                raise ValueError()
        except ValueError:
            return self.send_error(400)
        token = None
        with ready:
            ready.wait_for(lambda: STOP.is_set() or STATE['sequence'] != after,timeout=1.2)
            f = STATE.get('frame')
            if fresh(f) and f.seq!=after and args.get('pause')==['1']:
                token = secrets.token_hex(12)
                held[token]=f
                while len(held)>2:
                    held.popitem(last=False)
        if not fresh(f) or STOP.is_set():
            return self.send_error(503,'No recent frame')
        if f.seq==after:
            self.send_response(204)
            self.end_headers()
            return
        self.reply(packet(f,step,token),'application/octet-stream')

    def download(self,path,token):
        with ready:
            f = held.get(token) if token else STATE.get('frame')
        if token and f is None:
            return self.send_error(410,'Paused frame expired')
        if not token and not fresh(f):
            return self.send_error(503,'No recent frame')
        if path!='/raw.png' and not f.status['published_valid_pixels']:
            return self.send_error(503,'Depth unavailable')
        if not cloud_lock.acquire(False):
            return self.send_error(503,'Export in progress')
        try:
            mime='application/octet-stream'
            if path=='/full.ply':
                data=ply_bytes(f.xyz[f.valid],f.rect[f.valid][:,::-1])
            elif path=='/depth_m.npy':
                stream=io.BytesIO()
                np.save(stream,f.xyz[:,:,2],allow_pickle=False)
                data=stream.getvalue()
            else:
                ok,png=cv2.imencode('.png',f.raw if path=='/raw.png' else f.color,
                                    [cv2.IMWRITE_PNG_COMPRESSION,1])
                if not ok:
                    return self.send_error(500)
                data=png.tobytes()
                mime='image/png'
        finally:
            cloud_lock.release()
        self.reply(data,mime,'K7_%d_%s'%(f.seq,path[1:]))
