"""Reusable rectification/SGBM pipeline. Geometry is expressed in metres."""
from dataclasses import dataclass
from time import perf_counter

import cv2
import numpy as np


@dataclass(frozen=True)
class DepthSettings:
    scale: float = .5
    near_m: float = .35
    far_m: float = 4.
    disparities: int | None = None
    block: int = 5
    lr_px: float = 1.
    confidence: float = 128.
    texture: float = 9.
    use_wls: bool = True
    subpixel_lr: bool = True
    match3: bool = False
    refine: bool = False
    normalize_exposure: bool = False
    allow_fallback: bool = False
    geometry_only: bool = False
    texture_window: int = 7


def support_mask(maps, size, block):
    x, y = maps
    width, height = size
    mask = ((x >= 0) & (y >= 0) & (x < width-1) & (y < height-1)).astype(np.uint8)
    return cv2.erode(mask, np.ones((block, block), np.uint8), borderType=cv2.BORDER_CONSTANT,
                     borderValue=0).astype(bool)


class StereoDepth:
    def __init__(self, cameras, original_size, settings=DepthSettings()):
        self.settings = s = settings
        if not (0 < s.scale <= 1 and .1 <= s.near_m < s.far_m <= 65.535
                and 3 <= s.block <= 21 and s.block % 2 == 1 and 0 < s.lr_px <= 4
                and 0 <= s.confidence <= 255 and 0 <= s.texture <= 255
                and 3 <= s.texture_window <= 31 and s.texture_window % 2 == 1):
            raise ValueError('Invalid depth settings')
        self.original_size = original_size
        self.size = width, height = tuple(round(value*s.scale) for value in original_size)
        scale = np.asarray(self.size) / np.asarray(original_size)
        self.projections, self.maps, self.support = [], [], []
        for camera in cameras:
            p = camera['P'].copy()
            p[:2] *= scale[:, None]
            if not np.isfinite(p).all() or min(p[0,0], p[1,1]) <= 0:
                raise ValueError('Invalid rectified projection')
            maps = cv2.initUndistortRectifyMap(camera['K'], camera['D'], camera['R'], p,
                                              self.size, cv2.CV_32FC1)
            self.projections.append(p)
            self.support.append(support_mask(maps, original_size, s.block))
            self.maps.append(cv2.convertMaps(*maps, cv2.CV_16SC2))
        p1, p2 = self.projections
        if not (np.allclose(p1[1],p2[1]) and np.allclose(p1[2],p2[2])
                and np.isclose(p1[0,0],p2[0,0]) and abs(p2[1,3]) < 1e-8):
            raise ValueError('The YAML files do not describe a common horizontal rectification')
        self.fb = float(p1[0,3] - p2[0,3])
        self.cx_delta = float(p1[0,2] - p2[0,2])
        if self.fb <= 0 or not .005 <= self.fb/p1[0,0] <= .10:
            raise ValueError('Invalid baseline/sign for K7. Check physical order and metres in YAML.')
        if s.geometry_only:
            return
        far_d = self.cx_delta + self.fb / s.far_m
        near_d = self.cx_delta + self.fb / s.near_m
        self.min_disparity = int(np.floor(min(self.cx_delta, far_d)))-1
        self.disparities = s.disparities or max(16, 16 * int(np.ceil((near_d+2-self.min_disparity)/16)))
        if (self.disparities < 16 or self.disparities % 16 or self.disparities >= width
                or self.min_disparity + self.disparities - 1 < near_d):
            raise ValueError(f'Disparity range must include {near_d:.2f} px at --min-depth {s.near_m:g} m')
        self.left_matcher = cv2.StereoSGBM_create(minDisparity=self.min_disparity,
            numDisparities=self.disparities, blockSize=s.block, P1=8*s.block**2, P2=32*s.block**2,
            disp12MaxDiff=1, uniquenessRatio=10, speckleWindowSize=80, speckleRange=2,
            mode=cv2.STEREO_SGBM_MODE_HH if s.match3 else cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        contrib = getattr(cv2, 'ximgproc', None)
        has_wls = all(callable(getattr(contrib, name, None)) for name in
                      ('createRightMatcher', 'createDisparityWLSFilter'))
        if s.use_wls and not has_wls and not s.allow_fallback:
            raise RuntimeError('WLS requested but ximgproc is unavailable. Use filter=lr or auto explicitly.')
        self.wls = None
        self.filter_mode = 'lr_fallback' if s.use_wls and not has_wls else 'lr'
        if s.use_wls and has_wls:
            self.right_matcher = contrib.createRightMatcher(self.left_matcher)
            self.filter_mode = 'wls'
            self.wls = cv2.ximgproc.createDisparityWLSFilter(self.left_matcher)
            self.wls.setLambda(80000. if s.match3 else 8000.)
            self.wls.setSigmaColor(1.2 if s.match3 else 1.5)
        else:
            self.right_matcher = cv2.StereoSGBM_create(
                minDisparity=-self.min_disparity-self.disparities+1,
                numDisparities=self.disparities, blockSize=s.block,
                P1=8*s.block**2, P2=32*s.block**2, disp12MaxDiff=1,
                uniquenessRatio=10, speckleWindowSize=80, speckleRange=2,
                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        x, y, w, h = cv2.getValidDisparityROI((0,0,width,height), (0,0,width,height),
                                              self.min_disparity,self.disparities,s.block)
        if w <= 0 or h <= 0:
            raise ValueError('Empty disparity ROI')
        self.roi = np.zeros((height,width), bool)
        self.roi[y:y+h,x:x+w] = True
        self.x = np.arange(width,dtype=np.float32)[None,:]
        self.y = np.arange(height,dtype=np.int32)[:,None]
        self.texture_kernel = np.ones((s.texture_window, s.texture_window),np.uint8)
        self.map_y = np.broadcast_to(self.y.astype(np.float32),(height,width)).copy()

    def right_supported(self, x):
        return self.support[1][self.y,x.astype(np.int32).clip(0,self.size[0]-1)]

    def check_consistency(self, left, right):
        position = self.x - left
        width = self.size[0]
        nearest = np.rint(position).astype(np.int32).clip(0,width-1)
        min_right = self.right_matcher.getMinDisparity()-.5
        sampled = right[self.y,nearest]
        supported = self.support[1][self.y,nearest] & (sampled > min_right)
        if self.settings.subpixel_lr:
            lo = np.floor(position).astype(np.int32).clip(0,width-1)
            hi = np.minimum(lo+1,width-1)
            a, b = right[self.y,lo], right[self.y,hi]
            # Do not interpolate across a missing sample or a depth boundary.
            smooth = ((a > min_right) & (b > min_right) & (np.abs(a-b) <= 1.)
                      & self.support[1][self.y,lo] & self.support[1][self.y,hi])
            sampled = np.where(smooth,a+(b-a)*(position-lo),sampled)
        return ((position >= 0) & (position <= width-1) & supported
                & (np.abs(left+sampled) <= self.settings.lr_px))

    def refine_disparity(self, left, right, disparity, valid):
        """One robust photometric update on locally flat, supported disparity."""
        right = right.astype(np.float32)
        left = left.astype(np.float32)
        map_x = self.x - disparity
        aligned = cv2.remap(right,map_x,self.map_y,cv2.INTER_LINEAR)
        derivative = cv2.Sobel(right,cv2.CV_32F,1,0,ksize=3,scale=.125)
        gradient = cv2.remap(derivative,map_x,self.map_y,cv2.INTER_LINEAR)
        error = left-aligned
        window = (7,7)
        mean_error = cv2.blur(error,window)
        covariance = cv2.blur(error*gradient,window)-mean_error*cv2.blur(gradient,window)
        variance = cv2.blur(gradient*gradient,window)-cv2.blur(gradient,window)**2
        local_delta = cv2.dilate(disparity,self.texture_kernel)-cv2.erode(disparity,self.texture_kernel)
        usable = (valid & (local_delta <= 1.) & (variance >= 7.) & (np.abs(mean_error) < 15.))
        shift = np.zeros(disparity.shape,np.float32)
        np.divide(-covariance,variance,out=shift,where=usable)
        np.clip(shift,-.5,.5,out=shift)
        return disparity+shift

    def compute(self, left, right):
        start = perf_counter()
        s = self.settings
        if any(im.shape[:2][::-1] != self.original_size or im.ndim != 3 or im.shape[2] != 3
               for im in (left,right)):
            raise ValueError('Expected calibrated size and BGR input in physical left/right order')
        rect = [cv2.remap(im,*maps,cv2.INTER_LINEAR) for im,maps in zip((left,right),self.maps)]
        gray = [cv2.cvtColor(im,cv2.COLOR_BGR2GRAY) for im in rect]
        photometry = {'gain': 1., 'offset': 0.}
        if s.normalize_exposure:
            # Compare intensity distributions over the shared rectified support.
            # Stereo pixels at the same coordinate need not observe the same object.
            shared = (self.support[0] & self.support[1])[::8, ::8]
            if np.count_nonzero(shared) >= 100:
                left_q, right_q = [np.percentile(img[::8, ::8][shared], (10, 50, 90)) for img in gray]
                span_l, span_r = left_q[2]-left_q[0], right_q[2]-right_q[0]
                if min(span_l, span_r) >= 4:
                    gain = float(np.clip(span_l/span_r, .5, 2.))
                    offset = float(np.clip(left_q[1]-gain*right_q[1], -64., 64.))
                    lut = np.rint(np.clip(np.arange(256)*gain+offset, 0, 255)).astype(np.uint8)
                    gray[1] = cv2.LUT(gray[1], lut)
                    photometry = {'gain': gain, 'offset': offset}
        rect_seconds = perf_counter()-start
        match_start = perf_counter()
        dl16 = self.left_matcher.compute(*gray)
        dr16 = self.right_matcher.compute(*gray[::-1])
        dl, dr = (d.astype(np.float32)/16 for d in (dl16,dr16))
        match_seconds = perf_counter()-match_start
        filter_start = perf_counter()
        if self.wls is not None:
            guide = gray[0] if s.match3 else rect[0]
            disp = self.wls.filter(dl16,guide,disparity_map_right=dr16).astype(np.float32)/16
            confidence = self.wls.getConfidenceMap()
        else:
            disp = dl
            confidence = np.full(dl.shape,255,np.float32)
        potential = self.roi & self.support[0] & (dl > self.min_disparity-.5)
        lr = self.check_consistency(dl,dr)
        consistent = potential & lr
        confident = consistent & np.isfinite(confidence) & (confidence >= s.confidence) if self.wls is not None else consistent
        local_range = cv2.dilate(gray[0],self.texture_kernel)-cv2.erode(gray[0],self.texture_kernel)
        textured = confident & (local_range >= s.texture)
        filtered = textured & (disp > self.min_disparity-.5) & (np.abs(disp-dl) <= 1.)
        final_position = self.x - disp
        final_x = np.rint(final_position)
        filtered &= ((final_position >= 0) & (final_position <= self.size[0]-1)
                     & self.right_supported(final_x))
        if s.refine:
            disp = self.refine_disparity(*gray,disp,filtered)
        filter_seconds = perf_counter()-filter_start
        depth_start = perf_counter()
        disparity = disp - self.cx_delta
        depth = np.full(disp.shape,np.nan,np.float32)
        np.divide(self.fb,disparity,out=depth,where=filtered & (disparity > .01))
        valid = np.isfinite(depth) & (depth >= s.near_m) & (depth <= s.far_m)
        depth[~valid] = np.nan
        p = self.projections[0].astype(np.float32)
        xyz = np.empty((*depth.shape,3),np.float32)
        xyz[...,0] = ((self.x-p[0,2])*depth-p[0,3])/p[0,0]
        xyz[...,1] = ((self.y-p[1,2])*depth-p[1,3])/p[1,1]
        xyz[...,2] = depth
        runtime = dict(rectify_ms=rect_seconds*1000, match_ms=match_seconds*1000,
                       filter_ms=filter_seconds*1000, depth_ms=(perf_counter()-depth_start)*1000)
        stages = [('raw',potential),('consistent',consistent),('confidence',confident),
                  ('texture',textured),('filtered',filtered),('valid',valid)]
        width, height = self.size
        center = np.s_[height//4:3*height//4, width//4:3*width//4]
        counts = {name: int(np.count_nonzero(mask)) for name, mask in stages}
        roi_counts = {name: int(np.count_nonzero(mask[center])) for name, mask in stages}
        runtime['compute_ms'] = (perf_counter()-start)*1000
        self.diagnostics = dict(times=runtime, pixels=counts, roi_pixels=roi_counts,
                                filter=self.filter_mode, confidence_available=self.wls is not None,
                                exposure=photometry)
        return rect,dl,dr,disp,confidence,consistent,xyz,valid,self.min_disparity


def disparity_color(disparity, valid, focal_baseline, cx_delta):
    """Fixed scale in normalized disparity with invalid pixels black."""
    normalized = np.where(valid,(disparity-cx_delta)/focal_baseline,0)
    values = np.rint(np.clip(normalized*.5,0,1)*255).astype(np.uint8)
    output = cv2.applyColorMap(values,cv2.COLORMAP_TURBO)
    output[~valid] = 0
    return output
