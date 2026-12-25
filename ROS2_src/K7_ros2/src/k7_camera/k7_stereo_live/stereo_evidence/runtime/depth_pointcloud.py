"""Create metric depth and RGB PLY from new left/right YAML, with SGBM + WLS.

Input order MUST match calibration. Invalid depth is
NaN in NPY, zero in 16-bit PNG; WLS-filled holes are never made valid by filtering.
XYZ uses the rectified camera-1 optical axes: right, down, forward, metres.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from image_io import read_image, write_image
from params import field_config, load_config, check_eye_size, depth_settings
from depth_engine import DepthSettings, StereoDepth, disparity_color


def load_camera(path):
    doc = yaml.safe_load(path.read_text(encoding='utf-8'))
    def mat(key):
        v = doc[key]
        return np.array(v['data'], np.float64).reshape(v['rows'], v['cols'])
    return (int(doc['image_width']), int(doc['image_height'])), {
        'K': mat('camera_matrix'), 'D': mat('distortion_coefficients'),
        'R': mat('rectification_matrix'), 'P': mat('projection_matrix')}


def write_ply(path, xyz, rgb):
    vertices = np.empty(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                       ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    for i, k in enumerate(['x', 'y', 'z']):
        vertices[k] = xyz[:, i]
    for i, k in enumerate(['red', 'green', 'blue']):
        vertices[k] = rgb[:, i]
    header = ('ply\nformat binary_little_endian 1.0\n'
              'comment rectified camera1 optical XYZ metres: right down forward\n'
              f'element vertex {len(xyz)}\nproperty float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with path.open('wb') as f:
        f.write(header.encode('ascii'))
        vertices.tofile(f)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', type=Path, required=True, help='Calibration output directory')
    parser.add_argument('--left-image', type=Path, required=True, help='Physical-left image path')
    parser.add_argument('--right-image', type=Path, required=True, help='Physical-right image path')
    parser.add_argument('--output', type=Path, required=True, help='Unique output directory for this image pair')
    parser.add_argument('--truth-m', type=float, help='Known perpendicular depth of textured plane in center ROI')
    parser.add_argument('--step', type=int, default=2)
    field_config(parser)
    args=parser.parse_args()
    sections, effective = load_config(parser, args.config, 'capture', 'depth')
    capture_mode = sections['capture']
    settings = depth_settings(sections['depth'])
    cv2.setNumThreads(sections['depth']['threads'])
    if args.step < 1:
        parser.error('Point-cloud step must be positive')
    size1, cam1 = load_camera(args.calibration/'left.yaml')
    size2, cam2 = load_camera(args.calibration/'right.yaml')
    if size1 != size2:
        raise ValueError('Calibration resolutions differ')
    lp, rp = args.left_image, args.right_image
    left, right = read_image(lp), read_image(rp)
    if left.shape[1::-1] != size1 or right.shape[1::-1] != size1:
        raise ValueError('Input size differs from calibration; do not resize raw inputs')
    cv2.setNumThreads(2)
    check_eye_size(parser, size1, capture_mode)
    engine = StereoDepth([cam1,cam2],size1,settings)
    rect, raw_left, raw_right, disp, confidence, lr_consistent, xyz, valid, mind = engine.compute(left, right)
    from validate_geometry import geometry_report
    if args.truth_m is not None and not (0 < args.truth_m < float('inf')):
        parser.error('Invalid reference distance')
    geometry_engine = engine if settings.scale >= .5 else StereoDepth([cam1,cam2],size1,DepthSettings(scale=.5, geometry_only=True))
    geometry = geometry_report(geometry_engine, left, right, args.truth_m)
    if geometry['status'] in ('vertical_mismatch', 'wrong_disparity_sign', 'wrong_disparity_scale') or (
            args.truth_m is not None and geometry['status'] != 'pass'):
        valid.fill(False)
        xyz.fill(np.nan)
    method = 'opencv_sgbm'
    out = args.output
    if out.exists() and any(out.iterdir()):
        parser.error('Output directory must be empty to protect previous depth results')
    out.mkdir(parents=True, exist_ok=True)
    (out/'diagnostics.json').write_text(json.dumps(dict(**engine.diagnostics,geometry=geometry,effective_settings=effective,published_valid_pixels=int(np.count_nonzero(valid))),indent=2), encoding='utf-8')
    depth = xyz[:, :, 2]
    np.save(out/f'depth_m_{method}.npy', depth, allow_pickle=False)
    np.save(out/f'disparity_px_{method}.npy', np.where(valid, disp, np.nan), allow_pickle=False)
    np.save(out/f'disparity_left_raw_px_{method}.npy', raw_left, allow_pickle=False)
    np.save(out/f'disparity_right_raw_px_{method}.npy', raw_right, allow_pickle=False)
    write_image(out/f'valid_mask_{method}.png', valid.astype(np.uint8)*255)
    write_image(out/f'lr_consistency_mask_{method}.png', lr_consistent.astype(np.uint8)*255)
    if engine.wls is not None:
        write_image(out/f'wls_confidence_{method}.png', np.clip(confidence, 0, 255).astype(np.uint8))
    write_image(out/f'disparity_wls_color_{method}.png', disparity_color(disp,valid,engine.fb,engine.cx_delta))
    mm = np.zeros(depth.shape, np.uint16)
    mm[valid] = np.rint(depth[valid]*1000).astype(np.uint16)
    write_image(out/f'depth_mm16_{method}.png', mm)
    colors = np.zeros((*depth.shape, 3), np.uint8)
    indices = np.zeros(depth.shape, np.uint8)
    indices[valid] = np.rint(255*(1-(depth[valid]-.1)/(settings.far_m-.1))).astype(np.uint8)
    colors[valid] = cv2.applyColorMap(indices, cv2.COLORMAP_TURBO)[valid]
    write_image(out/f'depth_color_{method}.png', colors)
    write_image(out/f'rectified_left_{method}.png', rect[0])
    write_image(out/f'rectified_right_{method}.png', rect[1])
    if not valid.any():
        print('No valid depth. Review diagnostics for matching, confidence, texture and range.')
    sample = valid[::args.step, ::args.step]
    cloud = xyz[::args.step, ::args.step][sample]
    rgb = rect[0][::args.step, ::args.step][sample][:, ::-1]
    sampled_y, sampled_x = np.indices(sample.shape)
    sampled_x = (sampled_x*args.step)[sample]
    sampled_y = (sampled_y*args.step)[sample]
    p1 = cam1['P'].copy()
    p1[:2] *= np.array([valid.shape[1]/left.shape[1], valid.shape[0]/left.shape[0]])[:, None]
    projected_u = (p1[0, 0]*cloud[:, 0] + p1[0, 2]*cloud[:, 2] + p1[0, 3]) / cloud[:, 2]
    projected_v = (p1[1, 1]*cloud[:, 1] + p1[1, 2]*cloud[:, 2] + p1[1, 3]) / cloud[:, 2]
    reprojection_error_px = np.hypot(projected_u-sampled_x, projected_v-sampled_y)
    np.save(out/f'pointcloud_uv_px_{method}.npy', np.column_stack([sampled_x, sampled_y]), allow_pickle=False)
    write_ply(out/f'pointcloud_{method}.ply', cloud, rgb)
    report = dict(calibration=str(args.calibration.resolve()), left_image=str(lp.resolve()), right_image=str(rp.resolve()),
        method=f'{method} calibration + OpenCV SGBM'+(' + WLS' if engine.wls is not None else ' + LR'),
        scale=settings.scale, min_disparity=mind, num_disparities=engine.disparities, block_size=settings.block,
        left_right_consistency_px=settings.lr_px, raw_filtered_consistency_px=1., valid_pixel_fraction=float(valid.mean()),
        depth_m_quantiles=np.percentile(depth[valid], [0, 50, 90, 100]).tolist() if valid.any() else [], points=len(cloud),
        coordinate_frame='rectified camera1 optical: X right, Y down, Z forward; metres',
        reprojection_pixel_error=dict(median=float(np.median(reprojection_error_px)),
                                      p95=float(np.percentile(reprojection_error_px, 95)),
                                      max=float(np.max(reprojection_error_px))) if len(cloud) else None,
        invalid='NPY NaN; uint16 PNG zero; no invalid points in PLY',
        limitation='Single-pair output; known-distance acceptance must be assessed across repeated trials')
    (out/f'depth_report_{method}.yaml').write_text(yaml.safe_dump(report, sort_keys=False), encoding='utf-8')
    print(json.dumps(report, indent=2), flush=True)
    if not valid.any():
        raise SystemExit(2)


if __name__ == '__main__':
    main()
