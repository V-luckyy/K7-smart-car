"""Per-pixel causal moving average, limited to consecutive real stereo samples."""
from pathlib import Path
import cv2 as cv
import numpy as np
import yaml

class Temporal:
    def __init__(self, projection):
        self.projection = projection
        c = yaml.safe_load(Path(__file__).with_suffix('.yaml').read_text())
        self.gap = float(c['max_gap_s'])
        self.gray_delta = int(c['max_gray_delta'])
        self.relative = float(c['relative_depth'])
        self.floor = float(c['floor_m'])
        self.cap = float(c['max_delta_m'])
        self.far_cap = float(c['far_cap_m'])
        self.growth = float(c['growth'])
        self.window = int(c['window'])
        if not (0 < self.gap <= .3 and 0 < self.gray_delta <= 20
                and 0 < self.relative <= .03 and 0 <= self.floor <= .003
                and .03 <= self.far_cap <= .24 and 0 < self.growth <= .13
                and 0 < self.cap <= .04 and 2 <= self.window <= 10):
            raise ValueError('Temporal parameters out of bounds')
        bins = np.maximum(0.,(np.arange(256)-.5)/63.)
        limits = np.minimum(bins*self.relative+self.floor,self.cap)
        # At distance Z, a fixed disparity error gives depth noise proportional
        # to Z^2. Keep the original near gate up to one metre, then increase
        # smoothly. The nearer of both measurements always sets the bound.
        limits += self.growth*np.maximum(0.,bins*bins-1.)
        limits = np.minimum(limits,np.minimum(.115*bins,self.far_cap))
        self.limit_lut = limits.astype(np.float32)
        self.edge_lut = np.maximum(0,np.floor(np.minimum(limits*2.25,.28)*63.-1)).astype(np.uint8)
        self.reciprocal = (1./np.maximum(1,np.arange(256))).astype(np.float32)
        self.kernel = np.ones((3,3),np.uint8)
        self.previous = None

    def initialize(self, z, valid):
        h,w = z.shape
        fx,fy,cx,cy,tx,ty = self.projection()
        if tx != 0 or ty != 0:
            raise ValueError('Expected the physical left optical centre')
        y,x = np.indices((h,w),dtype=np.float32)
        self.rays = ((x-cx)/fx,(y-cy)/fy)
        self.history = [None]*self.window
        self.history[0] = z
        self.slot = 1
        self.total = z.copy()
        self.length = valid.astype(np.uint8)
        self.up = np.zeros_like(valid,np.uint8)
        self.down = np.zeros_like(valid,np.uint8)
        self.mean = z
        self.work = [np.empty_like(z) for _ in range(2)]

    def apply(self, ts, bgr, xyz, valid, available):
        info = dict(window=self.window,blended=0,full=0,mean_history=0.,reset='unavailable')
        if not available:
            self.previous = None
            self.history = []
            return xyz, info
        z = cv.extractChannel(xyz,2)
        gray = cv.cvtColor(bgr,cv.COLOR_BGR2GRAY)
        prev = self.previous
        self.previous = (ts,gray,z)
        if prev is None or z.shape != prev[2].shape or not 0 < ts-prev[0] <= self.gap:
            self.initialize(z,valid)
            info.update(reset='first_or_gap',mean_history=1.)
            return xyz,info
        _,old_gray,old_z = prev
        diff,tmp = self.work
        # Both the last observation and the window estimate must agree.
        cv.absdiff(z,old_z,dst=diff)
        cv.absdiff(z,self.mean,dst=tmp)
        cv.max(diff,tmp,dst=diff)
        cv.min(z,old_z,dst=tmp)
        cv.min(tmp,self.mean,dst=tmp)
        bins = cv.convertScaleAbs(tmp,alpha=63.)
        cv.LUT(bins,self.limit_lut,dst=tmp)
        use = cv.compare(diff,tmp,cv.CMP_LT)
        # Stop averaging sustained approach/recession even for low-contrast objects.
        # Three consecutive same-direction steps over 0.5 mm indicate a trend.
        cv.subtract(z,old_z,dst=tmp)
        for counter,cut,op in ((self.up,.0005,cv.CMP_GT),(self.down,-.0005,cv.CMP_LT)):
            cv.add(counter,1,dst=counter)
            cv.bitwise_and(counter,cv.compare(tmp,cut,op),dst=counter)
        trend=cv.max(self.up,self.down)
        cv.bitwise_and(use,cv.compare(trend,3,cv.CMP_LT),dst=use)
        # A single noisy neighbour should not erase the whole neighbourhood.
        # Always reject a direct appearance change or a moving 3x3 patch.
        change = cv.absdiff(gray,old_gray)
        patch = cv.blur(change,(3,3))
        cv.compare(change,self.gray_delta,cv.CMP_LE,dst=change)
        cv.compare(patch,self.gray_delta//2,cv.CMP_LE,dst=patch)
        cv.bitwise_and(use,change,dst=use)
        cv.bitwise_and(use,patch,dst=use)
        cv.bitwise_and(use,valid.view(np.uint8),dst=use)
        cv.bitwise_and(use,cv.compare(self.length,0,cv.CMP_GT),dst=use)
        # Reject strong depth edges. Range bins only gate the full precision data.
        cv.convertScaleAbs(z,alpha=63.,dst=bins)
        edge_limit = cv.LUT(bins,self.edge_lut)
        cv.morphologyEx(bins,cv.MORPH_GRADIENT,self.kernel,dst=bins)
        cv.compare(bins,edge_limit,cv.CMP_LE,dst=bins)
        cv.bitwise_and(use,bins,dst=use)
        # O(1) per pixel. Remove an expired value only for an uninterrupted streak.
        expired = self.history[self.slot]
        if expired is not None:
            full = cv.compare(self.length,self.window,cv.CMP_EQ)
            cv.subtract(self.total,expired,dst=self.total,mask=full)
        self.history[self.slot] = z
        self.slot = (self.slot+1)%self.window
        restart = cv.compare(use,0,cv.CMP_EQ)
        cv.add(self.total,z,dst=self.total)
        cv.copyTo(z,restart,self.total)
        cv.add(self.length,1,dst=self.length)
        cv.min(self.length,self.window,dst=self.length)
        cv.copyTo(valid.view(np.uint8),restart,self.length)
        cv.LUT(self.length,self.reciprocal,dst=tmp)
        self.mean = cv.multiply(self.total,tmp)
        # Reproject on the calibrated ray; all rejected pixels are bitwise current.
        xx = cv.multiply(self.mean,self.rays[0],dst=diff)
        yy = cv.multiply(self.mean,self.rays[1],dst=tmp)
        out = cv.merge((xx,yy,self.mean))
        cv.copyTo(xyz,restart,out)
        n = cv.countNonZero(valid.view(np.uint8))
        info.update(reset='none',blended=cv.countNonZero(use),
                    full=cv.countNonZero(cv.compare(self.length,self.window,cv.CMP_EQ)),
                    mean_history=round(cv.sumElems(self.length)[0]/max(n,1),3))
        return out,info
