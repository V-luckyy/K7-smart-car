"""Conservative second pass for uncertain, currently measured stereo matches."""
from pathlib import Path
import cv2 as cv
import numpy as np
import yaml

CFG = yaml.safe_load(Path(__file__).with_suffix('.yaml').read_text())

class Evidence:
    def __init__(self,engine):
        self.e = engine
        self.old = None
        self.c = c = CFG
        k = c['penalty_scale']
        if not (1 <= k <= 1.5 and 32 <= c['confidence_floor'] <= c['stable_floor'] < 128
                and 0 < c['max_raw_wls_px'] <= .75 and 0 < c['max_time_delta_px'] <= .5
                and .01 < c['max_patch_spread_px'] <= 1 and 0 < c['max_gray_delta'] <= 12
                and 2 <= c['min_anchor_count'] <= 25 and 0 < c['max_gap_s'] <= .24):
            raise ValueError('Evidence parameters out of bounds')
        # Both matchers must use the same smoothness penalties.
        lm = engine.left_matcher
        lm.setP1(round(lm.getP1()*k))
        lm.setP2(round(lm.getP2()*k))
        engine.right_matcher = cv.ximgproc.createRightMatcher(lm)
        self.domain = engine.roi & engine.support[0]
        self.offset_y,self.offset_x = np.mgrid[-1:2,-1:2].reshape(2,-1)
        self.p = engine.projections[0].astype(np.float32)
        h,w = self.domain.shape
        self.box = np.s_[h//4:3*h//4,w//4:3*w//4]
        if engine.wls is None:
            raise ValueError('Expected WLS')

    def apply(self,ts,rect,xyz,valid,raw,d,confidence,lr,available):
        e,c = self.e,self.c
        prior = self.old
        self.old = None
        n = int(np.count_nonzero(valid))
        stats = dict(base=n,base_box=int(np.count_nonzero(valid[self.box])),added=0,
                     added_box=0,dark=0,weak=0,candidates=0)
        if not available or not n:
            return stats
        # lr already contains the original subpixel LR consistency and support checks.
        # Never use invalid disparity, zero confidence, out-of-range or occluded data.
        # Extract only sub-threshold matches; never reconsider an already confident
        # rejection (texture, range, support). Unfiltered LR is mandatory.
        gray=cv.cvtColor(rect[0],cv.COLOR_BGR2GRAY)
        low=cv.inRange(confidence,float(c['confidence_floor']),float(e.settings.confidence))
        low &= lr.view(np.uint8)
        loc=cv.findNonZero(low)
        seen=np.zeros_like(valid)
        self.old=(ts,gray,d,valid.copy(),seen)
        if loc is None:
            return stats
        x,y=loc.reshape(-1,2).T
        q=d[y,x]
        take=(confidence[y,x]<e.settings.confidence)&~valid[y,x]
        take &= (q>=e.cx_delta+e.fb/e.settings.far_m)&(q<=e.cx_delta+e.fb/e.settings.near_m)
        take &= abs(raw[y,x]-q)<=c['max_raw_wls_px']
        support=cv.boxFilter(valid.view(np.uint8),cv.CV_8U,(5,5),normalize=False)
        take &= support[y,x]>=c['min_anchor_count']
        contrast=cv.morphologyEx(gray,cv.MORPH_GRADIENT,e.texture_kernel)
        take &= contrast[y,x]>=e.settings.texture
        x=x[take]; y=y[take]
        # Evaluate spread only on candidates. LR support keeps them off image edges.
        patch=d[y[:,None]+self.offset_y,x[:,None]+self.offset_x]
        near=np.ptp(patch,axis=1)<=c['max_patch_spread_px']
        x=x[near]; y=y[near]
        seen[y,x]=True
        stats['candidates']=len(x)
        if prior is None or not 0 < ts-prior[0] <= c['max_gap_s'] or not len(x):
            return stats
        _,oldgray,oldd,oldstrong,oldcandidate=prior
        take=oldstrong[y,x] | (oldcandidate[y,x] & (confidence[y,x]>=c['stable_floor']))
        take &= abs(gray[y,x].astype(np.int16)-oldgray[y,x])<=c['max_gray_delta']
        take &= abs(d[y,x]-oldd[y,x])<=c['max_time_delta_px']
        x=x[take]; y=y[take]
        q = d[y,x]
        # Reproject only the current disparity. Check actual right-image support.
        xr = np.rint(x-q).astype(np.int32)
        z = e.fb/(q-e.cx_delta)
        good = ((xr>=e.border)&(xr<e.size[0]-e.border)&(z>=e.settings.near_m)
                &(z<=e.settings.far_m)&np.isfinite(z))
        good &= e.support[1][y,xr.clip(0,e.size[0]-1)]
        # Tighten the range test on approach. Reject changes greater than
        # 2.5 percent at short distances and 6 percent elsewhere.
        good &= abs(q-oldd[y,x])<=np.where(z<=1,.025,.06)*(q-e.cx_delta)
        y,x,z = y[good],x[good],z[good]
        p = self.p
        xyz[y,x,0] = ((x-p[0,2])*z-p[0,3])/p[0,0]
        xyz[y,x,1] = ((y-p[1,2])*z-p[1,3])/p[1,1]
        xyz[y,x,2] = z
        valid[y,x] = True
        stats.update(added=len(x),added_box=int(np.count_nonzero(valid[self.box]))-stats['base_box'],
                     dark=int(np.sum(gray[y,x]<65)),weak=int(np.sum(contrast[y,x]<24)))
        return stats
