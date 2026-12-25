import time
import cv2
import numpy as np
from depth_engine import StereoDepth
from capture_calibration import configure_exposure
from realtime_depth import STOP


class FastDepth(StereoDepth):
    """Keep the same subpixel test. OpenCV samples two neighbors in parallel."""
    def prepare_support(self):
        # Check the actual remap after the device-specific vertical correction.
        # If it has internal holes, keep the original per-pixel support tests.
        border = self.settings.block // 2
        expected = np.zeros_like(self.support[1])
        expected[border:-border, border:-border] = True
        self.regular = np.array_equal(self.support[1], expected)
        self.border = border
        self.good_rows = expected[:, border:border+1].copy()

    def right_supported(self, x):
        if self.regular:
            return self.good_rows & (x >= self.border) & (x < self.size[0]-self.border)
        return self.support[1][self.y,x.astype(np.int32).clip(0,self.size[0]-1)]

    def check_consistency(self, left, right):
        if not self.settings.subpixel_lr:
            return super().check_consistency(left, right)
        pos = self.x - left
        expected = self.right_matcher.getMinDisparity() - .5
        width = self.size[0]
        # SGBM disparities are in exact sixteenths. Tie-breaking follows np.rint.
        lo = np.floor(pos)
        hi = lo + np.float32(1)
        a = cv2.remap(right, lo, self.map_y, cv2.INTER_NEAREST, borderMode=cv2.BORDER_REPLICATE)
        b = cv2.remap(right, hi, self.map_y, cv2.INTER_NEAREST, borderMode=cv2.BORDER_REPLICATE)
        ok_a = self.right_supported(lo) & (a > expected)
        ok_b = self.right_supported(hi) & (b > expected)
        near_a = np.rint(pos) == lo
        smooth = ok_a & ok_b & (cv2.absdiff(a, b) <= 1.)
        nearest = np.where(near_a, a, b)
        sampled = np.where(smooth, a + (b-a)*(pos-lo), nearest)
        return ((pos >= 0) & (pos <= width-1) & np.where(near_a, ok_a, ok_b)
                & (np.abs(left+sampled) <= self.settings.lr_px))

def receive(cap, shape, lock, slot, buffers, switch_after):
    """Publish only the newest decoded frame. Track driver and application clocks separately."""
    count = failures = 0
    start = time.monotonic()
    next_buffers = buffers
    driver_last = 0.
    try:
        while not STOP.is_set():
            if switch_after and time.monotonic()-start >= switch_after:
                next_buffers = 2
                switch_after = 0
            if next_buffers:
                if int(cap.get(cv2.CAP_PROP_BUFFERSIZE)) != next_buffers:
                    if not cap.set(cv2.CAP_PROP_BUFFERSIZE, next_buffers):
                        raise RuntimeError('Cannot set V4L2 buffers')
                    configure_exposure(cap, None)
                actual = int(cap.get(cv2.CAP_PROP_BUFFERSIZE))
                if actual != next_buffers:
                    raise RuntimeError('V4L2 buffers not applied')
                print('V4L2 actual buffers:', actual, flush=True)
                next_buffers = 0
            ok, image = cap.read()
            now = time.monotonic()
            if not ok:
                failures += 1
                if failures >= 30:
                    raise RuntimeError('Camera read failed')
                continue
            failures = 0
            if image.shape[:2] != shape:
                raise RuntimeError('Unexpected camera resolution')
            stamp = cap.get(cv2.CAP_PROP_POS_MSEC)*.001
            # OpenCV V4L2 may return zero or use another clock domain.
            ts = stamp if stamp > driver_last and 0 <= now-stamp < 5 else None
            driver_last = stamp
            count += 1
            with lock:
                slot.update(frame=image, sequence=count, captured=now, driver_ts=ts, buffers=actual)
    except Exception:
        STOP.set()
        raise
