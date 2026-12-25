"""K7 three-panel preview. Internal capture and publish loop for live_evidence.py."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import os
import signal
import sys
import threading
import time

os.environ.setdefault("OPENCV_OPENCL_RUNTIME", "disabled")
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

from near import build, check
from capture_calibration import open_stereo_capture, configure_exposure, split_physical_eyes
from live_capture import receive
from params import load_config, field_config, depth_settings, check_eye_size
from validate_geometry import stereo_frame_fault
from live_preview import _paint
from realtime_depth import STATE, STOP, ThreadedServer, ply_bytes

from viewer_http import Viewer, configure, post_frame

snapshot=threading.Event()

def cpu_ticks():
    """Linux aggregate counters. Guest time is already included in user/nice."""
    try:
        with open('/proc/stat', 'rb') as f:
            row = f.readline().split()
        if len(row) < 9 or row[0] != b'cpu':
            return None
        ticks = list(map(int, row[1:9]))
        return sum(ticks), ticks[3] + ticks[4]
    except (OSError, ValueError):
        return None


class PreviewStats:
    """Single ordered encoder. Count published images, never camera sequence gaps."""
    def __init__(self):
        self.start = None
        self.last = None
        self.ticks = None
        self.metrics = None
        self.frames = self.valid = 0
        self.compute = self.age = 0.

    def update(self, now, status):
        if self.last is None or now - self.last > STATE['stale_s']:
            self.start = self.last = now
            self.ticks = cpu_ticks()
            self.frames = self.valid = 0
            self.compute = self.age = 0.
            self.metrics = None
            return None
        self.last = now
        self.frames += 1
        self.valid += status['status'] == 'available'
        self.compute += status['times']['compute_ms']
        self.age += status['age_at_encode_ms']
        elapsed = now - self.start
        if elapsed >= 1.:
            ticks = cpu_ticks()
            cpu = None
            if ticks is not None and self.ticks is not None:
                total = ticks[0] - self.ticks[0]
                idle = ticks[1] - self.ticks[1]
                if total > 0 and 0 <= idle <= total:
                    cpu = 100. * (total - idle) / total
            self.metrics = dict(fps=self.frames/elapsed, valid_fps=self.valid/elapsed,
                                compute_ms=self.compute/self.frames, read_to_jpeg_ms=self.age/self.frames,
                                cpu_pct=cpu, window_s=elapsed)
            self.start, self.ticks = now, ticks
            self.frames = self.valid = 0
            self.compute = self.age = 0.
        return self.metrics


stats = PreviewStats()

def request_snapshot(signum,frame):
    snapshot.set()

def save_pair(root,n,ts,pair,valid,xyz,rect,status):
    out=root/('frame_%d_%d'%(time.time_ns(),n))
    out.mkdir(parents=True)
    for side,img in zip(('left','right'),pair):
        if not cv2.imwrite(str(out/(side+'.png')),img,[cv2.IMWRITE_PNG_COMPRESSION,1]):
            raise IOError(side)
    np.save(out/'depth_m.npy',xyz[:,:,2])
    cv2.imwrite(str(out/'mask.png'),valid.astype('uint8')*255)
    cv2.imwrite(str(out/'rectified.png'),rect[0])
    (out/'cloud.ply').write_bytes(ply_bytes(xyz[valid],rect[0][valid][:,::-1]))
    (out/'capture.json').write_text(json.dumps(dict(sequence=n,monotonic_capture=ts,truth_m=None,
        **{k:v for k,v in status.items() if k!='sequence'}),allow_nan=False,indent=2))
    print('Saved',out,flush=True)



def geometry(engine, left, right):
    start = time.monotonic()
    report = check(engine, left, right)
    return report, (time.monotonic()-start)*1000


def publish(seq, captured, raw_left, rect, xyz, valid, near, far, status):
    start = time.monotonic()
    depth = np.ascontiguousarray(xyz[..., 2])
    gain = 255. / (far - near)
    depth_rgb = _paint(depth, valid, -gain, gain*far)
    h, w = depth.shape
    roi = depth[h//4:3*h//4, w//4:3*w//4]
    good = np.isfinite(roi)
    coverage = float(good.mean())
    med = float(np.median(roi[good])) if coverage >= .70 else None
    status.update(roi_readable=med is not None,roi_min_coverage=.70)
    # One encoder for the raw physical view, depth and aligned texture.
    raw_preview = cv2.resize(raw_left, (w,h), interpolation=cv2.INTER_LINEAR)
    ok, encoded = cv2.imencode('.jpg',cv2.hconcat((raw_preview,depth_rgb,rect[0])),
                               [cv2.IMWRITE_JPEG_QUALITY,85])
    if not ok:
        raise RuntimeError('JPEG encoding failed')
    jpg = encoded.tobytes()
    now = time.monotonic()
    stamp = status.pop('driver_ts')
    status['driver_to_encode_ms'] = (now-stamp)*1000 if stamp is not None else None
    status['driver_to_read_ms'] = (captured-stamp)*1000 if stamp is not None else None
    status.update(roi_coverage=coverage, roi_median_m=med,
                  jpeg_render_ms=(now-start)*1000, age_at_encode_ms=(now-captured)*1000)
    status['performance'] = stats.update(now, status)
    status['cloud_points'] = status['published_valid_pixels']
    post_frame(seq, captured, jpg, status, raw_left, rect[0], depth_rgb, xyz, valid)


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog='Add --audit to compare against the original matcher on live captures.')
    parser.add_argument('--capture-near',action='store_true',help='One explicit bench capture when ROI indicates 14.5 to 15.5 cm. Not ground truth.')
    parser.add_argument('--dev', type=int)
    parser.add_argument('--port', type=int, default=18905)
    parser.add_argument('--stale-seconds', type=float, default=3.)
    parser.add_argument('--buffers', type=int, choices=(1,2), default=1)
    parser.add_argument('--trial-seconds', type=float, default=0., help='Switch once from one to two buffers')
    field_config(parser)
    parser.set_defaults(config=ROOT/'final.yaml',dev=73,port=18905)
    args = parser.parse_args()
    if not sys.platform.startswith('linux'):
        parser.error('Run the camera on K7 Linux via SSH. Windows can display the forwarded page.')
    signal.signal(signal.SIGUSR1,request_snapshot)
    signal.signal(signal.SIGTERM, lambda *_: STOP.set())
    if not (1 <= args.port <= 65535 and 0 < args.stale_seconds <= 60):
        parser.error('Invalid port or stale timeout')
    sections, effective = load_config(parser, args.config, 'capture', 'depth', announce=False)
    capture = sections['capture']
    settings = depth_settings(sections['depth'])
    cv2.setNumThreads(sections['depth']['threads'])
    engine,checker,trim = build(args.config)
    check_eye_size(parser, engine.original_size, capture)
    width, height = engine.original_size
    w,h = engine.size
    configure(ROOT, engine)
    print('Bench trim:',trim,'match:',engine.size,engine.disparities,flush=True)
    slot = {'frame': None, 'sequence': 0, 'captured': 0.}
    lock = threading.Lock()
    STATE['stale_s'] = args.stale_seconds
    server = ThreadedServer(('127.0.0.1',args.port), Viewer)
    cap = None
    serving = None
    reader = None
    try:
        cap = open_stereo_capture(args.dev, engine.original_size, capture['fps'], capture['fourcc'], latest_only=True)
        configure_exposure(cap, None)
        reader = threading.Thread(target=receive, daemon=True,
            args=(cap,(height,2*width),lock,slot,args.buffers,args.trial_seconds))
        reader.start()
        if {4,5,6,7}.issubset(os.sched_getaffinity(0)):
            os.sched_setaffinity(0,{4,5,6,7})
        serving = threading.Thread(target=server.serve_forever, daemon=True)
        serving.start()
        print('Ready: /align /index.mjpg /health.json /pointcloud.ply', flush=True)
        seq = 0
        next_check = 0.
        pending = None
        with ThreadPoolExecutor(max_workers=2) as workers:
            while not STOP.is_set():
                with lock:
                    n, ts = slot['sequence'], slot['captured']
                    driver_ts, buffers = slot.get('driver_ts'), slot.get('buffers')
                    frame = slot['frame'] if n != seq else None
                if frame is None:
                    time.sleep(.001)
                    continue
                dropped = n-seq-1
                seq = n
                left, right = split_physical_eyes(frame, 2*width, capture['left_half'])
                fault = stereo_frame_fault(left, right)
                # Read-only inputs. Wait for the current check before publishing its frame.
                job = None
                if time.monotonic() >= next_check:
                    job = workers.submit(geometry, checker, left, right)
                    next_check = time.monotonic() + 1.
                rect, _, _, disp, _, consistent, xyz, valid, _ = engine.compute(left, right)
                applied = trim
                geom_ms = 0.
                if job is not None:
                    report, geom_ms = job.result()
                if fault or report['status'] != 'pass':
                    valid.fill(False)
                    xyz.fill(np.nan)
                count = int(np.count_nonzero(valid))
                status = dict(status=fault or (report['status'] if report['status'] != 'pass'
                              else ('available' if count else 'no_valid_depth')), source='v4l2', match_size=engine.size, num_disparities=engine.disparities,
                              sequence=seq, buffers=buffers, driver_ts=driver_ts, geometry=report, geometry_ms=geom_ms,
                              skipped_camera_frames=dropped, published_valid_pixels=count,
                              effective_settings=effective, y_shift_check_px=applied, **engine.diagnostics)
                if args.capture_near and count:
                    h,w=valid.shape
                    center=xyz[h//4:3*h//4,w//4:3*w//4,2]
                    v=center[np.isfinite(center)]
                    if v.size >= .70*center.size and .145<=np.median(v)<=.155:
                        snapshot.set()
                        args.capture_near=False
                if snapshot.is_set():
                    snapshot.clear()
                    save_pair(ROOT/'results'/'captures',seq,ts,(left,right),valid,xyz,rect,status)
                # At most one encoder job. No unbounded queue and no old depth re-used.
                if pending is not None:
                    pending.result()
                pending = workers.submit(publish, seq, ts, left, rect, xyz, valid, settings.near_m,
                                         settings.far_m, status)
            if pending is not None:
                pending.result()
    except KeyboardInterrupt:
        pass
    finally:
        STOP.set()
        if serving is not None:
            server.shutdown()
        server.server_close()
        if reader is not None:
            reader.join(timeout=1.)
        if cap is not None:
            cap.release()
