import http.server
import json
import socketserver
import threading
import time
import numpy as np


STATE = {'lock': threading.Lock(), 'jpeg': None, 'cloud': None, 'sequence': 0, 'updated': 0., 'stale_s': 1., 'status': {'status':'waiting'}}
cloud_lock = threading.Lock()

STOP = threading.Event()

class ThreadedServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

class PreviewHandler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == '/health.json':
            with STATE['lock']:
                status = dict(STATE['status'])
                if STATE['updated'] and time.monotonic()-STATE['updated'] > STATE['stale_s']:
                    status['status'] = 'stale'
            data = json.dumps(status,allow_nan=False).encode()
            self.send_response(200)
            self.send_header('Content-Type','application/json')
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length',str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if self.path == '/pointcloud.ply':
            with STATE['lock']:
                cloud = STATE['cloud'] if time.monotonic()-STATE['updated'] <= STATE['stale_s'] else None
            if cloud is None:
                self.send_error(503, 'Point cloud is not ready')
                return
            if not cloud_lock.acquire(blocking=False):
                self.send_error(503, 'Point cloud export in progress')
                return
            try:
                seq, xyz, mask, left = cloud
                data = ply_bytes(xyz[mask], left[mask][:, ::-1])
            finally:
                cloud_lock.release()
            self.send_response(200)
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Frame-Sequence',str(seq))
            self.send_header('Content-Type', 'application/octet-stream')
            self.send_header('Content-Disposition', 'inline; filename="current.ply"')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if self.path not in ('/', '/index.mjpg'):
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        last_sequence = -1
        try:
            while not STOP.is_set():
                with STATE['lock']:
                    jpeg, sequence = STATE['jpeg'], STATE['sequence']
                    if STATE['updated'] and time.monotonic()-STATE['updated'] > STATE['stale_s']:
                        break
                if jpeg is None or sequence == last_sequence:
                    time.sleep(.01)
                    continue
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n')
                self.wfile.write(jpeg)
                self.wfile.write(b'\r\n')
                last_sequence = sequence
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def log_message(self, *_args):
        pass

def ply_bytes(xyz, rgb):
    cloud = np.asarray(xyz, np.float32).reshape(-1, 3)
    colors = np.asarray(rgb, np.uint8).reshape(-1, 3)
    rows = np.empty(len(cloud), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                       ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    for col, name in enumerate(('x', 'y', 'z')):
        rows[name] = cloud[:, col]
    for col, name in enumerate(('red', 'green', 'blue')):
        rows[name] = colors[:, col]
    header = ('ply\nformat binary_little_endian 1.0\n'
              'comment rectified physical-left optical frame; XYZ metres, right down forward\n'
              f'element vertex {len(rows)}\nproperty float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    return header.encode('ascii') + rows.tobytes()
