from dataclasses import replace
import numpy as np
import cv2
from validate_geometry import stereo_frame_fault
from live_capture import FastDepth


class DetailDepth(FastDepth):
    def __init__(self,cameras,size,settings):
        super().__init__(cameras,size,replace(settings,refine=True))
        self.window = np.ones((9,9),np.uint8)
        self.dmin = self.cx_delta+self.fb/settings.far_m
        self.dmax = self.cx_delta+self.fb/settings.near_m

    def refine_disparity(self,left,right,disp,valid):
        # Do not promote rejected samples or smooth across depth jumps.
        inside = cv2.inRange(disp,self.dmin,self.dmax)
        inside = cv2.bitwise_and(inside,valid.view(np.uint8))
        full = cv2.erode(inside,self.window,borderType=cv2.BORDER_CONSTANT,borderValue=0)
        spread = cv2.morphologyEx(disp,cv2.MORPH_GRADIENT,self.window)
        avg = cv2.blur(disp,(9,9))
        use = (full != 0) & (spread <= .8) & (cv2.absdiff(avg,disp) <= .28)
        refined = disp.copy()
        cv2.copyTo(avg,use.view(np.uint8),refined)
        return refined

def refined_geometry(engine, left, right):
    """Refine mutual ORB matches in both axes before applying the original gates."""
    fault = stereo_frame_fault(left, right)
    report = dict(match_count=0, truth_m=None, status=fault or 'insufficient_features')
    if fault:
        return report
    orb = cv2.ORB_create(nfeatures=800, nlevels=3, fastThreshold=10)
    images, keys, descriptors = [], [], []
    for image, maps, support in zip((left, right), engine.maps, engine.support):
        # Map first to avoid converting the entire 1920 x 1080 image.
        gray = cv2.cvtColor(cv2.remap(image, *maps, cv2.INTER_LINEAR), cv2.COLOR_BGR2GRAY)
        k, d = orb.detectAndCompute(gray, support.astype(np.uint8) * 255)
        if d is None or len(d) < 2:
            return report
        images.append(gray)
        keys.append(k)
        descriptors.append(d)
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

    def matches(a, b):
        return {m.queryIdx: m.trainIdx for m, n in matcher.knnMatch(a, b, k=2)
                if m.distance < .72 * n.distance}

    forward = matches(*descriptors)
    reverse = matches(*descriptors[::-1])
    pairs = [(keys[0][i].pt, keys[1][j].pt) for i, j in forward.items()
             if reverse.get(j) == i]
    report['mutual_matches'] = len(pairs)
    if len(pairs) < 20:
        return report
    p, q = np.array(pairs, np.float32).transpose(1, 0, 2).copy()
    opts = dict(winSize=(11, 11), maxLevel=0, flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
    u, ok1, _ = cv2.calcOpticalFlowPyrLK(*images, p, q.copy(), **opts)
    v, ok2, _ = cv2.calcOpticalFlowPyrLK(*images[::-1], u, p.copy(), **opts)
    # No horizontal or vertical motion prior. Reject ambiguous tracks symmetrically.
    good = ((ok1 & ok2).ravel().astype(bool) & (np.linalg.norm(v-p, axis=1) < .75)
            & (np.linalg.norm(u-q, axis=1) < 3.))
    count = int(good.sum())
    report['match_count'] = count
    if count < max(20, .7 * len(pairs)):
        return report
    delta = (p-u)[good]
    dy = float(np.percentile(np.abs(delta[:, 1]), 90))
    disp = delta[:, 0] - engine.cx_delta
    positive = float(np.mean(disp > .1))
    report.update(vertical_p90_px=dy, vertical_median_px=float(np.median(delta[:, 1])),
                  disparity_median_px=float(np.median(disp)), positive_fraction=positive,
                  check_size=list(engine.size))
    report['vertical_spread_px'] = float(np.percentile(abs(delta[:, 1]-report['vertical_median_px']),90))
    report['grid_cells'] = len(np.unique((p[good] * 3 / engine.size).astype(int),axis=0))
    if dy > 1.5:
        report['status'] = 'vertical_mismatch'
    elif positive < .9:
        report['status'] = ('wrong_disparity_sign' if np.count_nonzero(abs(disp) > .75) >= 20
                            else 'insufficient_features')
    else:
        report['status'] = 'pass'
    return report
