"""Offline A4 checkerboard stereo calibration; paths and measured square size are caller supplied.

Directory order is preserved: left/*.png is camera 1; right/*.png is camera 2.
Negative disparity is supported; physical camera roles are not inferred.
No previous calibration is read. Detection cache is bound to input SHA256s.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import re

import cv2
import numpy as np
import yaml

PATTERN = None
SQUARE_M = None
SWAP_DIRS = False
CRITERIA = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-8)


def set_board(pattern, square_mm, left_dir_is):
    global PATTERN, SQUARE_M, SWAP_DIRS
    if len(pattern) != 2 or min(pattern) < 3 or not np.isfinite(square_mm) or square_mm <= 0:
        raise ValueError('Provide two inner corner counts and a positive measured square edge')
    if left_dir_is not in ('physical_left','physical_right'):
        raise ValueError('Explicitly identify the physical camera for the left directory')
    PATTERN = tuple(int(value) for value in pattern)
    SQUARE_M = square_mm/1000
    SWAP_DIRS = left_dir_is == 'physical_right'


def read_image(path, flags=cv2.IMREAD_COLOR):
    image = cv2.imdecode(np.fromfile(path, np.uint8), flags)
    if image is None:
        raise ValueError(f'Cannot decode {path}')
    return image


def write_image(path, image):
    ok, data = cv2.imencode(Path(path).suffix, image)
    if not ok:
        raise ValueError(f'Cannot encode {path}')
    data.tofile(path)


def pairs_from(root):
    def files(side):
        result = {}
        extensions = {'.png', '.jpg', '.jpeg', '.bmp', '.tif', '.tiff'}
        for p in sorted((root / side).iterdir()):
            if not p.is_file() or p.suffix.lower() not in extensions:
                continue
            grouped = re.fullmatch(r'第([0-9]{2})组([0-9]{3})照片', p.stem)
            if grouped:
                pair_id = int(grouped[1]) * 1000 + int(grouped[2])
            else:
                match = re.search(r'(\d+)$', p.stem)
                if not match:
                    raise ValueError(f'Missing numeric pair ID: {p}')
                pair_id = int(match[1])
            if pair_id in result:
                raise ValueError(f'Missing or duplicate numeric pair ID: {p}')
            result[pair_id] = p
        return result
    left, right = files('left'), files('right')
    if left.keys() != right.keys():
        raise ValueError(f'Unpaired images: {left.keys() ^ right.keys()}')
    for i in left:
        if left[i].stem.endswith('照片') != right[i].stem.endswith('照片'):
            raise ValueError(f'Grouped and legacy names cannot form a pair: {left[i]}, {right[i]}')
    if not left:
        raise ValueError('No image pairs')
    if SWAP_DIRS:
        left, right = right, left
    return [(i, left[i], right[i]) for i in sorted(left)]


def build_training_manifest(root, rows):
    manifest = []
    for row in rows:
        for side in ('left', 'right'):
            manifest.append(dict(
                pair=row['pair'], side=side,
                path=(root / side / row[side]).relative_to(root).as_posix(),
                sha256=row[f'{side}_sha256'], size=row['size']))
    manifest.sort(key=lambda item: (item['pair'], item['side']))
    payload = json.dumps(manifest, sort_keys=True, separators=(',', ':')).encode('utf-8')
    return manifest, hashlib.sha256(payload).hexdigest()


def build_file_manifest(root, pairs, expected_size):
    manifest = []
    for pair_id, left_path, right_path in pairs:
        pair_sizes = []
        for side, path in (('left', left_path), ('right', right_path)):
            image = read_image(path, cv2.IMREAD_UNCHANGED)
            size = [int(image.shape[1]), int(image.shape[0])]
            pair_sizes.append(size)
            if tuple(size) != tuple(expected_size):
                raise ValueError(f'{path} has size {tuple(size)}; calibration requires {tuple(expected_size)}')
            manifest.append(dict(
                pair=pair_id, side=side, path=path.relative_to(root).as_posix(),
                sha256=hashlib.sha256(path.read_bytes()).hexdigest(), size=size))
        if pair_sizes[0] != pair_sizes[1]:
            raise ValueError(f'Left/right image sizes differ for pair {pair_id}: {pair_sizes}')
    manifest.sort(key=lambda item: (item['pair'], item['side']))
    payload = json.dumps(manifest, sort_keys=True, separators=(',', ':')).encode('utf-8')
    return manifest, hashlib.sha256(payload).hexdigest()


def object_grid():
    obj = np.zeros((np.prod(PATTERN), 3), np.float32)
    obj[:, :2] = np.mgrid[:PATTERN[0], :PATTERN[1]].T.reshape(-1, 2) * SQUARE_M
    return obj


def detect(image):
    ok, c = cv2.findChessboardCornersSB(image, PATTERN, flags=cv2.CALIB_CB_EXHAUSTIVE)
    method = 'SB'
    if not ok:
        method = 'classic_subpix'
        ok, c = cv2.findChessboardCorners(image, PATTERN,
                flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            cv2.cornerSubPix(image, c, (7, 7), (-1, -1), CRITERIA)
    return (c.reshape(-1, 1, 2).astype(np.float32) if ok else None), method


def detect_pair(pair):
    idx, lp, rp = pair
    a, b = read_image(lp, 0), read_image(rp, 0)
    if a.shape != b.shape:
        raise ValueError(f'Resolution mismatch, pair {idx}')
    lc, lm = detect(a)
    rc, rm = detect(b)
    row = dict(pair=idx, left=lp.name, right=rp.name, size=list(a.shape[::-1]),
               left_sha256=hashlib.sha256(lp.read_bytes()).hexdigest(),
               right_sha256=hashlib.sha256(rp.read_bytes()).hexdigest(),
               detected=lc is not None and rc is not None, methods=[lm, rm])
    if row['detected']:
        # Parallel fixed stereo cameras: corresponding grids share direction.
        # Record every reversal; do not silently exchange the camera roles.
        def score(c):
            delta = (c-lc).reshape(-1, 2)
            return float(np.linalg.norm(delta-np.median(delta, axis=0), axis=1).mean())
        reverse = score(rc[::-1]) < score(rc)
        if reverse:
            rc = rc[::-1].copy()
        row.update(left_corners=lc.reshape(-1, 2).tolist(),
                   right_corners=rc.reshape(-1, 2).tolist(), reversed_right=reverse,
                   board_bbox_left=np.r_[lc.min(axis=0).ravel(), lc.max(axis=0).ravel()].tolist(),
                   blur_laplacian_variance=[float(cv2.Laplacian(a, cv2.CV_64F).var()),
                                            float(cv2.Laplacian(b, cv2.CV_64F).var())])
    return row


def points(rows):
    return ([object_grid().copy() for _ in rows],
            [np.array(r['left_corners'], np.float32).reshape(-1, 1, 2) for r in rows],
            [np.array(r['right_corners'], np.float32).reshape(-1, 1, 2) for r in rows])


def fit(rows, size, radial_terms=2):
    obj, left, right = points(rows)
    flags = cv2.CALIB_FIX_K3 if radial_terms == 2 else 0
    print(f'Fitting {len(rows)} pairs, radial terms={radial_terms}', flush=True)
    al = cv2.calibrateCamera(obj, left, size, None, None, flags=flags, criteria=CRITERIA)
    ar = cv2.calibrateCamera(obj, right, size, None, None, flags=flags, criteria=CRITERIA)
    s = cv2.stereoCalibrate(obj, left, right, al[1], al[2], ar[1], ar[2], size,
            flags=cv2.CALIB_FIX_INTRINSIC, criteria=CRITERIA)
    R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(s[1], s[2], s[3], s[4], size,
            s[5], s[6], flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    if abs(P2[1, 3]) > abs(P2[0, 3]):
        raise ValueError('Vertical stereo is not supported by this SGBM pipeline')
    return dict(K_l=s[1], D_l=s[2], K_r=s[3], D_r=s[4], R=s[5], T=s[6], E=s[7], F=s[8],
                R1=R1, R2=R2, P1=P1, P2=P2, Q=Q, roi1=np.array(roi1), roi2=np.array(roi2),
                image_size=np.array(size), square_size_m=np.array(SQUARE_M),
                pattern=np.asarray(PATTERN), swap_dirs=np.asarray(SWAP_DIRS),
                rms=np.array([al[0], ar[0], s[0]]))


def summary(values):
    x = np.asarray(values)
    return dict(median=float(np.median(x)), p90=float(np.percentile(x, 90)),
                p95=float(np.percentile(x, 95)), max=float(np.max(x)))


def evaluate(params, rows):
    obj, left, right = points(rows)
    records = []
    for row, op, lp, rp in zip(rows, obj, left, right):
        ul = cv2.undistortPoints(lp, params['K_l'], params['D_l'], R=params['R1'], P=params['P1']).reshape(-1, 2)
        ur = cv2.undistortPoints(rp, params['K_r'], params['D_r'], R=params['R2'], P=params['P2']).reshape(-1, 2)
        _, rv, tv = cv2.solvePnP(op, lp, params['K_l'], params['D_l'])
        rot = cv2.Rodrigues(rv)[0]
        rvr = cv2.Rodrigues(params['R'] @ rot)[0]
        pr = cv2.projectPoints(op, rvr, params['R'] @ tv + params['T'], params['K_r'], params['D_r'])[0]
        pl = cv2.projectPoints(op, rv, tv, params['K_l'], params['D_l'])[0]
        error = np.concatenate([pl-lp, pr-rp]).reshape(-1, 2)
        xyz_h = cv2.triangulatePoints(params['P1'], params['P2'], ul.T, ur.T)
        xyz = (xyz_h[:3]/xyz_h[3]).T.reshape(PATTERN[1], PATTERN[0], 3)
        edges = np.r_[np.linalg.norm(np.diff(xyz, axis=0), axis=2).ravel(),
                      np.linalg.norm(np.diff(xyz, axis=1), axis=2).ravel()]
        normal = rot[:, 2]
        records.append(dict(pair=row['pair'], reprojection_rms_px=float(np.sqrt(np.mean(np.sum(error**2, axis=1)))),
            vertical_abs_px=summary(np.abs(ul[:, 1]-ur[:, 1])), disparity_median_px=float(np.median(ul[:, 0]-ur[:, 0])),
            edge_length_median_m=float(np.median(edges)), edge_relative_error_p90=float(np.percentile(abs(edges/SQUARE_M-1), 90)),
            board_origin_z_m=float(tv[2, 0]), board_tilt_deg=float(np.degrees(np.arccos(np.clip(abs(normal[2]), 0, 1))))))
    dy = []
    for lp, rp in zip(left, right):
        ul = cv2.undistortPoints(lp, params['K_l'], params['D_l'], R=params['R1'], P=params['P1'])
        ur = cv2.undistortPoints(rp, params['K_r'], params['D_r'], R=params['R2'], P=params['P2'])
        dy.extend(abs(ul[:, 0, 1]-ur[:, 0, 1]).tolist())
    return dict(pairs=records, vertical_abs_px=summary(dy),
                reprojection_rms_px=summary([r['reprojection_rms_px'] for r in records]),
                edge_relative_error_p90=summary([r['edge_relative_error_p90'] for r in records]))


def write_camera(path, name, size, K, D, R, P, square_size_m, camera_order):
    def matrix(a):
        a = np.atleast_2d(a)
        return dict(rows=a.shape[0], cols=a.shape[1], data=a.ravel().tolist())
    doc = dict(image_width=int(size[0]), image_height=int(size[1]), camera_name=name,
               camera_matrix=matrix(K), distortion_model='plumb_bob',
               distortion_coefficients=matrix(D.reshape(1, -1)),
               rectification_matrix=matrix(R), projection_matrix=matrix(P))
    path.write_text(f'# A4 checkerboard; square={square_size_m:.9g} m; {camera_order}.\n'+
                    yaml.safe_dump(doc, sort_keys=False), encoding='utf-8')


def export(params, out, camera_order):
    out.mkdir(parents=True, exist_ok=True)
    size = params['image_size']
    square_size_m = float(params['square_size_m'])
    write_camera(out/'left.yaml', 'physical_left_camera', size, params['K_l'], params['D_l'], params['R1'], params['P1'], square_size_m, camera_order)
    write_camera(out/'right.yaml', 'physical_right_camera', size, params['K_r'], params['D_r'], params['R2'], params['P2'], square_size_m, camera_order)
    np.savez_compressed(out/'stereo_params.npz', **params)


def previews(params, rows, root, out):
    size = tuple(int(x) for x in params['image_size'])
    maps = [cv2.initUndistortRectifyMap(params['K_'+s], params['D_'+s], params['R'+n], params['P'+n], size, cv2.CV_32FC1)
            for s, n in [('l', '1'), ('r', '2')]]
    thumbs = []
    for row in rows:
        left_folder = 'right' if SWAP_DIRS else 'left'
        im = read_image(root/left_folder/row['left'])
        c = np.array(row['left_corners'], np.float32).reshape(-1, 1, 2)
        cv2.drawChessboardCorners(im, PATTERN, c, True)
        im = cv2.resize(im, (384, 216))
        cv2.putText(im, str(row['pair']), (8, 25), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 255), 2)
        thumbs.append(im)
    while len(thumbs) % 5:
        thumbs.append(np.zeros_like(thumbs[0]))
    write_image(out/'contact_sheet.png', np.vstack([np.hstack(thumbs[i:i+5]) for i in range(0, len(thumbs), 5)]))
    canvas = np.zeros((size[1], size[0], 3), np.uint8)
    for row in rows:
        c = np.array(row['left_corners'], np.int32)
        cv2.polylines(canvas, [cv2.convexHull(c)], True, (60, 120, 60), 1)
        cv2.circle(canvas, tuple(c.mean(axis=0).astype(int)), 4, (0, 255, 255), -1)
    write_image(out/'coverage.png', canvas)
    for row in [rows[0], rows[len(rows)//2], rows[-1]]:
        folders = ('right', 'left') if SWAP_DIRS else ('left', 'right')
        images = [read_image(root/folder/row[side]) for folder, side in zip(folders, ('left', 'right'))]
        rect = [cv2.remap(im, *mp, cv2.INTER_LINEAR) for im, mp in zip(images, maps)]
        joined = np.hstack(rect)
        for y in range(0, size[1], 60):
            cv2.line(joined, (0, y), (2*size[0]-1, y), (0, 255, 0), 1)
        write_image(out/f'rectified_{row["pair"]:03d}.png', cv2.resize(joined, (1920, 540)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True, help='Training image-pair root containing left/ and right/')
    parser.add_argument('--holdout-dataset', type=Path, required=True,
                        help='Independent holdout image-pair root; validated before fitting')
    parser.add_argument('--output', type=Path, required=True, help='New output directory for this calibration run')
    parser.add_argument('--square-size-mm', type=float, help='Measured checker square edge in millimetres')
    parser.add_argument('--pattern', nargs=2, type=int, help='Inner corners W H')
    parser.add_argument('--left-dir-is', choices=('physical_left','physical_right'))
    parser.add_argument('--workers', type=int, default=4)
    args = parser.parse_args()
    missing = [field for field in ('pattern','square_size_mm','left_dir_is') if getattr(args,field) is None]
    if missing:
        parser.exit(3, 'Missing: ' + ', '.join('--'+field.replace('_','-') for field in missing) + '\n')
    set_board(args.pattern,args.square_size_mm,args.left_dir_is)
    args.camera_order = 'output=physical_left,physical_right; left_dir='+args.left_dir_is
    root, holdout_root, out = args.dataset.resolve(), args.holdout_dataset.resolve(), args.output.resolve()
    if root == holdout_root or root in holdout_root.parents or holdout_root in root.parents:
        parser.error('Training and holdout datasets must be separate directories')
    if out == root or out == holdout_root or root in out.parents or holdout_root in out.parents:
        parser.error('Calibration output must be outside both image datasets')
    if out.exists() and any(path.name != 'detections.json' for path in out.iterdir()):
        parser.error('Output directory must be new or contain only the hash-validated detections.json cache')
    out.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    pairs = pairs_from(root)
    cache = out/'detections.json'
    rows = None
    if cache.exists():
        doc = json.loads(cache.read_text(encoding='utf-8'))
        hashes = [(i, hashlib.sha256(l.read_bytes()).hexdigest(), hashlib.sha256(r.read_bytes()).hexdigest()) for i, l, r in pairs]
        if doc['pattern'] == list(PATTERN) and hashes == [(r['pair'], r['left_sha256'], r['right_sha256']) for r in doc['rows']]:
            rows = doc['rows']
    if rows is None:
        rows = []
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            for row in pool.map(detect_pair, pairs):
                rows.append(row)
                if len(rows) % 10 == 0:
                    print(f'Detected {len(rows)}/{len(pairs)}', flush=True)
        cache.write_text(json.dumps(dict(pattern=PATTERN, rows=rows), indent=2), encoding='utf-8')
    sizes = {tuple(r['size']) for r in rows}
    if len(sizes) != 1:
        raise ValueError(f'Mixed image dimensions: {sizes}')
    good = [r for r in rows if r['detected']]
    if len(good) < 50:
        raise ValueError(f'Only {len(good)} pairs detected; the A4 workflow requires at least 50 valid pairs')
    size = sizes.pop()
    holdout_pairs = pairs_from(holdout_root)
    if len(holdout_pairs) < 15:
        raise ValueError(f'Only {len(holdout_pairs)} holdout pairs supplied; the A4 workflow requires at least 15')
    holdout_manifest, holdout_manifest_sha256 = build_file_manifest(holdout_root, holdout_pairs, size)
    training_manifest, training_manifest_sha256 = build_file_manifest(root, pairs, size)
    training_hashes = {item['sha256'] for item in training_manifest}
    holdout_hashes = {item['sha256'] for item in holdout_manifest}
    overlaps = sorted(training_hashes & holdout_hashes)
    if overlaps:
        raise ValueError(f'Training and holdout images overlap by content: {len(overlaps)} SHA256 hashes')
    (out/'training_manifest.json').write_text(json.dumps({
        'dataset': str(root), 'image_count': len(training_manifest),
        'sha256': training_manifest_sha256, 'images': training_manifest,
    }, indent=2), encoding='utf-8')
    (out/'holdout_manifest.json').write_text(json.dumps({
        'dataset': str(holdout_root), 'image_count': len(holdout_manifest),
        'sha256': holdout_manifest_sha256, 'images': holdout_manifest,
    }, indent=2), encoding='utf-8')
    # Chronological development block within the training dataset.
    split = len(good)*4//5
    training, validation = good[:split], good[split:]
    trials = []
    for radial in [2, 3]:
        params = fit(training, size, radial)
        metrics = evaluate(params, validation)
        trials.append((radial, params, metrics))
    # Prefer the simpler model unless the higher-order term improves validation.
    chosen = 1 if trials[1][2]['vertical_abs_px']['p90'] < .95*trials[0][2]['vertical_abs_px']['p90'] else 0
    radial, split_params, heldout = trials[chosen]
    final = fit(good, size, radial)
    export(final, out, args.camera_order)
    full = evaluate(final, good)
    boxes = np.array([r['board_bbox_left'] for r in good])
    report = dict(method='OpenCV SB + Zhang monocular + fixed-intrinsic stereoCalibrate + stereoRectify',
        opencv_version=cv2.__version__, board_squares=[PATTERN[0]+1, PATTERN[1]+1], inner_corners=list(PATTERN), square_size_m=SQUARE_M,
        camera_order=args.camera_order,
        old_parameters_used=False, image_size=list(size), training_dataset=str(root),
        holdout_dataset=str(holdout_root),
        input_pairs=len(rows), detected_pairs=len(good), final_fit_pair_count=len(good),
        training_manifest='training_manifest.json', training_manifest_sha256=training_manifest_sha256,
        holdout_pair_count=len(holdout_pairs), holdout_manifest='holdout_manifest.json',
        holdout_manifest_sha256=holdout_manifest_sha256, training_holdout_sha256_overlap_count=0,
        missing_pair_ids=sorted(set(range(pairs[0][0], pairs[-1][0]+1))-{p[0] for p in pairs}),
        reversed_right_pair_ids=[r['pair'] for r in good if r['reversed_right']],
        failed_pair_ids=[r['pair'] for r in rows if not r['detected']], radial_terms=radial,
        final_fit_pair_ids=[r['pair'] for r in good],
        rms_left_right_stereo_px=final['rms'].tolist(), baseline_m=float(np.linalg.norm(final['T'])),
        T_m=final['T'].ravel().tolist(), validation_training_ids=[r['pair'] for r in training],
        validation_heldout_ids=[r['pair'] for r in validation],
        model_comparison=[dict(radial_terms=t[0], heldout=t[2], baseline_m=float(np.linalg.norm(t[1]['T']))) for t in trials],
        heldout=heldout, full_dataset=full,
        corner_bbox_extent_normalized=(np.r_[boxes[:, :2].min(axis=0), boxes[:, 2:].max(axis=0)]/np.tile(size, 2)).tolist(),
        caveats=['The development block is distinct from the independent holdout dataset.',
                 'Triangulated checkerboard edges are an internal consistency check, not an independent scale measurement.',
                 'No camera mounting extrinsics, 21-sector validation or vehicle stopping test performed.'])
    (out/'calibration_report.yaml').write_text(yaml.safe_dump(report, sort_keys=False), encoding='utf-8')
    previews(final, good, root, out)
    print(json.dumps({k: report[k] for k in ['input_pairs', 'detected_pairs', 'radial_terms', 'baseline_m', 'rms_left_right_stereo_px']}, indent=2), flush=True)
    print('Heldout vertical residual:', heldout['vertical_abs_px'], flush=True)


if __name__ == '__main__':
    main()
