"""Evaluate rectification on a separate, never-fitted checkerboard dataset."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

import calibrate_stereo as calibration_core
from calibrate_stereo import detect_pair, evaluate, pairs_from, read_image, write_image


def dataset_inventory(root, expected_size):
    """Hash all paired images and verify every image uses the calibrated size."""
    entries = []
    pair_rows = []
    for pair_id, left_path, right_path in pairs_from(root):
        pair_sizes = []
        for side, path in (('left', left_path), ('right', right_path)):
            image = read_image(path, cv2.IMREAD_UNCHANGED)
            size = (image.shape[1], image.shape[0])
            pair_sizes.append(size)
            entries.append({
                'pair': pair_id,
                'side': side,
                'path': path.relative_to(root).as_posix(),
                'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                'size': list(size),
            })
        if pair_sizes[0] != pair_sizes[1]:
            raise ValueError(f'Left/right image sizes differ for pair {pair_id}: {pair_sizes}')
        if pair_sizes[0] != expected_size:
            raise ValueError(f'Pair {pair_id} has size {pair_sizes[0]}, calibration expects {expected_size}')
        pair_rows.append({'pair': pair_id, 'size': list(pair_sizes[0])})
    entries.sort(key=lambda row: (row['pair'], row['side']))
    manifest_payload = json.dumps(entries, sort_keys=True, separators=(',', ':')).encode('utf-8')
    return entries, pair_rows, hashlib.sha256(manifest_payload).hexdigest()


def rectified_preview(pair, params, size, output_path):
    _, left_path, right_path = pair
    rectified = []
    corners = []
    for path, suffix, camera_index in ((left_path, 'l', 1), (right_path, 'r', 2)):
        image = read_image(path)
        K, D = params['K_' + suffix], params['D_' + suffix]
        R, P = params['R' + str(camera_index)], params['P' + str(camera_index)]
        maps = cv2.initUndistortRectifyMap(K, D, R, P, size, cv2.CV_32FC1)
        rectified.append(cv2.remap(image, *maps, cv2.INTER_LINEAR))
    pair_row = detect_pair(pair)
    for key, suffix, camera_index in (('left_corners', 'l', 1), ('right_corners', 'r', 2)):
        points = np.asarray(pair_row[key], np.float32).reshape(-1, 1, 2)
        rectified_points = cv2.undistortPoints(
            points, params['K_' + suffix], params['D_' + suffix],
            R=params['R' + str(camera_index)], P=params['P' + str(camera_index)])
        corners.append(rectified_points.reshape(-1, 2))
    for image, points, label in zip(rectified, corners, ('physical left', 'physical right')):
        for point in np.rint(points).astype(int):
            cv2.circle(image, tuple(point), 5, (0, 255, 0), 1, cv2.LINE_AA)
        cv2.putText(image, label, (20, 35), cv2.FONT_HERSHEY_SIMPLEX, .8,
                    (0, 255, 0), 2, cv2.LINE_AA)
    preview = cv2.hconcat(rectified)
    for y in range(0, preview.shape[0], 40):
        cv2.line(preview, (0, y), (preview.shape[1] - 1, y), (0, 180, 0), 1)
    write_image(output_path, preview)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', type=Path, required=True)
    parser.add_argument('--training-dataset', type=Path, required=True)
    parser.add_argument('--holdout-dataset', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    train = args.training_dataset.resolve()
    holdout = args.holdout_dataset.resolve()
    output = args.output.resolve()
    calibration_dir = args.calibration.resolve()
    if train == holdout or train in holdout.parents or holdout in train.parents:
        parser.error('Training and independent holdout datasets must be separate directories')
    if output == train or output == holdout or train in output.parents or holdout in output.parents:
        parser.error('Report and preview output must be outside both image datasets')

    with np.load(calibration_dir / 'stereo_params.npz') as saved:
        params = {key: saved[key] for key in saved.files}
    calibration_report = yaml.safe_load((calibration_dir / 'calibration_report.yaml').read_text(encoding='utf-8'))
    expected_manifest_hash = calibration_report.get('training_manifest_sha256')
    if not expected_manifest_hash:
        raise SystemExit('Calibration report lacks training_manifest_sha256; regenerate calibration with the current A4 tool')
    expected_holdout_hash = calibration_report.get('holdout_manifest_sha256')
    if not expected_holdout_hash:
        raise SystemExit('Calibration report lacks holdout_manifest_sha256; regenerate calibration with the current A4 tool')
    if 'pattern' not in params or 'swap_dirs' not in params:
        parser.exit(3,'Calibration lacks saved board or directory order. Refit with explicit settings.\n')
    calibration_core.set_board(params['pattern'],float(params['square_size_m'])*1000,
                               'physical_right' if bool(params['swap_dirs']) else 'physical_left')
    expected_size = tuple(int(value) for value in params['image_size'])
    train_manifest, train_pairs, train_manifest_sha = dataset_inventory(train, expected_size)
    holdout_manifest, holdout_pairs, holdout_manifest_sha = dataset_inventory(holdout, expected_size)
    if train_manifest_sha != expected_manifest_hash:
        raise SystemExit('The supplied training dataset does not match the calibration training manifest')
    if holdout_manifest_sha != expected_holdout_hash:
        raise SystemExit('The supplied independent holdout dataset does not match the pre-fit holdout manifest')
    if len(holdout_pairs) < 15:
        raise SystemExit(f'Only {len(holdout_pairs)} independent holdout pairs supplied; at least 15 are required')
    train_hashes = {entry['sha256'] for entry in train_manifest}
    holdout_hashes = {entry['sha256'] for entry in holdout_manifest}
    overlaps = sorted(train_hashes & holdout_hashes)
    if overlaps:
        raise SystemExit(f'Training/holdout image content overlaps: {len(overlaps)} SHA256 hashes')

    pair_paths = pairs_from(holdout)
    rows = [detect_pair(pair) for pair in pair_paths]
    good = [row for row in rows if row['detected']]
    if len(good) < 10:
        raise SystemExit(f'Only {len(good)} complete holdout pairs detected; at least 10 are required')
    metrics = evaluate(params, good)
    p95 = metrics['vertical_abs_px']['p95']
    worst_pair_p95 = max(pair['vertical_abs_px']['p95'] for pair in metrics['pairs'])
    sign_ok = all(pair['disparity_median_px'] > float(params['P1'][0,2]-params['P2'][0,2])
                  for pair in metrics['pairs'])
    status = ('pass' if p95 < .5 and worst_pair_p95 <= 1 and sign_ok else
              'fail' if p95 > 1 or not sign_ok else 'review')
    preview_pair_id = good[0]['pair']
    preview_pair = next(pair for pair in pair_paths if pair[0] == preview_pair_id)
    preview_path = output.with_name(output.stem + '_rectified_preview.png')
    rectified_preview(preview_pair, params, expected_size, preview_path)
    report = {
        'status': status,
        'worst_pair_vertical_p95_px': worst_pair_p95,
        'positive_disparity_direction': sign_ok,
        'calibration': str(calibration_dir),
        'calibrated_image_size': list(expected_size),
        'training_dataset': str(train),
        'independent_holdout_dataset': str(holdout),
        'training_pairs': len(train_pairs),
        'training_image_count': len(train_manifest),
        'training_manifest_sha256': train_manifest_sha,
        'holdout_pairs': len(holdout_pairs),
        'holdout_image_count': len(holdout_manifest),
        'holdout_manifest_sha256': holdout_manifest_sha,
        'cross_dataset_sha256_overlap_count': 0,
        'training_manifest': train_manifest,
        'holdout_manifest': holdout_manifest,
        'detected_pairs': len(good),
        'failed_pair_ids': [row['pair'] for row in rows if not row['detected']],
        'rectified_preview': str(preview_path),
        'vertical_abs_px': metrics['vertical_abs_px'],
        'reprojection_rms_px': metrics['reprojection_rms_px'],
        'edge_relative_error_p90': metrics['edge_relative_error_p90'],
        'pair_metrics': metrics['pairs'],
        'interpretation': 'Engineering screening only. Confirm metric depth independently at known distances.',
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(f'Holdout {status}: vertical P95={p95:.3f}px, worst pair={worst_pair_p95:.3f}px')
    if status != 'pass':
        raise SystemExit(2)


if __name__ == '__main__':
    main()
