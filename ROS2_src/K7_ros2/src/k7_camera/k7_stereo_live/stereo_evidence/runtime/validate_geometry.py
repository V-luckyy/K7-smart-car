"""Check rectified stereo orientation on a textured planar target before tuning."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from image_io import read_image
from params import field_config, load_config, check_eye_size, depth_settings
from depth_engine import DepthSettings, StereoDepth
from depth_pointcloud import load_camera


def stereo_frame_fault(left, right):
    # Detect a lost/blank view even between periodic feature checks.
    for side, image in (('left', left), ('right', right)):
        sampled = image[::8, ::8]
        if np.max(sampled) <= 8 or np.min(sampled) >= 247:
            return f'{side}_view_blank'
    return None


def geometry_report(engine, left, right, truth_m=None):
    """Mutual ORB matches computed before the dense disparity filter."""
    fault = stereo_frame_fault(left, right)
    if fault:
        return {'match_count': 0, 'truth_m': truth_m, 'status': fault}
    width, height = engine.size
    orb = cv2.ORB_create(nfeatures=1400, fastThreshold=8)
    features = []
    for image, maps, support in zip((left, right), engine.maps, engine.support):
        gray = cv2.remap(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), *maps, cv2.INTER_LINEAR)
        valid = support.copy()
        if truth_m is not None:
            valid[:height//4] = valid[3*height//4:] = False
            valid[:, :width//4] = valid[:, 3*width//4:] = False
        features.append(orb.detectAndCompute(gray, valid.astype(np.uint8)*255))
    (left_keys, left_descriptors), (right_keys, right_descriptors) = features
    matches = []
    if left_descriptors is not None and right_descriptors is not None and min(len(left_keys), len(right_keys)) >= 2:
        matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        forward = {a.queryIdx:a for a,b in matcher.knnMatch(left_descriptors,right_descriptors,k=2)
                   if a.distance < .72*b.distance}
        backward = {a.queryIdx:a.trainIdx for a,b in matcher.knnMatch(right_descriptors,left_descriptors,k=2)
                    if a.distance < .72*b.distance}
        matches = [a for a in forward.values() if backward.get(a.trainIdx) == a.queryIdx]
    outcome = {'match_count':len(matches), 'truth_m':truth_m, 'status':'insufficient_features'}
    if len(matches) < 20:
        return outcome
    delta = np.asarray([np.subtract(left_keys[m.queryIdx].pt,right_keys[m.trainIdx].pt) for m in matches])
    disparity = delta[:,0]-engine.cx_delta
    dy = float(np.percentile(np.abs(delta[:,1]),90))
    median = float(np.median(disparity))
    positive = float(np.mean(disparity > .1))
    outcome.update(vertical_p90_px=dy, disparity_median_px=median, positive_fraction=positive)
    if dy > 1.5:
        outcome['status'] = 'vertical_mismatch'
    elif positive < .9:
        if truth_m is None and np.count_nonzero(abs(disparity) > .75) < 20:
            outcome['status'] = 'insufficient_features'
            return outcome
        outcome['status'] = 'wrong_disparity_sign'
    elif truth_m is not None:
        expected = engine.fb/truth_m
        outcome['expected_disparity_px'] = expected
        outcome['status'] = 'pass' if abs(median-expected) <= max(.7,.10*expected) else 'wrong_disparity_scale'
    else:
        outcome['status'] = 'pass'
    return outcome


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--calibration',type=Path,required=True)
    cli.add_argument('--left',type=Path,required=True)
    cli.add_argument('--right',type=Path,required=True)
    cli.add_argument('--truth-m',type=float,required=True)
    cli.add_argument('--output',type=Path,required=True)
    field_config(cli)
    args=cli.parse_args()
    sections, _ = load_config(cli, args.config, 'capture')
    if not 0 < args.truth_m < float('inf'):
        cli.error('Truth distance must be positive and finite')
    if args.output.exists():
        cli.error('Choose a new report filename')
    sizes, cameras = zip(*(load_camera(args.calibration/(side+'.yaml')) for side in ('left','right')))
    left,right = (read_image(p) for p in (args.left,args.right))
    if sizes[0] != sizes[1] or any(im.shape[:2][::-1] != sizes[0] for im in (left,right)):
        cli.error('YAML and image sizes must all match')
    check_eye_size(cli, sizes[0], sections['capture'])
    engine = StereoDepth(cameras,sizes[0],DepthSettings(scale=1., geometry_only=True))
    report = geometry_report(engine,left,right,args.truth_m)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(report,indent=2))
    raise SystemExit(0 if report['status']=='pass' else 2)


if __name__=='__main__':
    main()