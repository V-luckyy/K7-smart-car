"""Screen paired chessboard data and bridge MATLAB stereo calibration to OpenCV."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
from collections import Counter
import json
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
import yaml

import calibrate_stereo as base

ORDER = 'left_dir=physical_left,right_dir=physical_right'
HERE = Path(__file__).resolve().parent


def dump(path, payload):
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False), encoding='utf-8')


def disjoint(train, holdout):
    if train == holdout or train in holdout.parents or holdout in train.parents:
        raise ValueError('训练与留出必须是独立目录')


def check_hashes(train, holdout):
    hashes = lambda rows: {r['sha256'] for r in rows}
    if hashes(train) & hashes(holdout):
        raise ValueError('训练与留出有重复图像，请重新划分，不要用连拍相邻帧冒充独立留出')
    for label, rows in (('训练', train), ('留出', holdout)):
        counts = Counter((row['side'], row['sha256']) for row in rows)
        duplicates = [(row['pair'],row['side']) for row in rows if counts[row['side'],row['sha256']] > 1]
        if duplicates:
            raise ValueError(f'{label}集有重复图像，保留每组中一个图对: {duplicates}')


def screen_pair(pair):
    idx, left, right = pair
    row = base.detect_pair(pair)
    row['quality'] = {}
    row['reasons'] = []
    occupied = []
    if not row['detected']:
        row['reasons'].append('两目未检出完整对应棋盘')
    for side, path in (('left', left), ('right', right)):
        gray = base.read_image(path, cv2.IMREAD_GRAYSCALE)
        points = np.asarray(row[side+'_corners'], np.float32).reshape(-1, 2) if row['detected'] else None
        if points is None:
            continue
        hull = cv2.convexHull(points)
        mask = np.zeros(gray.shape, np.uint8)
        cv2.fillConvexPoly(mask, np.rint(hull).astype(np.int32), 255)
        roi = gray[mask != 0]
        p10, p90 = np.percentile(roi, [10, 90])
        sharp = cv2.Laplacian(gray, cv2.CV_32F, ksize=1)[mask != 0].var()
        span = np.ptp(points, axis=0)
        w, h = row['size']
        cells = np.unique(np.clip((points / [w, h] * 3).astype(int), 0, 2), axis=0)
        occupied.extend((side, int(x), int(y)) for x, y in cells)
        row['quality'][side] = dict(contrast=float(p90-p10), sharpness=float(sharp),
            saturated_frac=float(np.mean(roi >= 250)), dark_frac=float(np.mean(roi <= 5)),
            coverage=float(cv2.contourArea(hull)/(w*h)), cells=cells.tolist())
        if p90-p10 < 35 or sharp < 8 or min(span) < 45:
            row['reasons'].append(f'{side}: 棋盘低对比、模糊或过小，请复核角点')
    row['use'] = not row['reasons']
    row['occupied'] = occupied
    return row


def prep(args):
    start = time.perf_counter()
    base.set_board(args.pattern,args.square_mm,args.left_dir_is)
    train, holdout, out = (p.resolve() for p in (args.train,args.holdout,args.output))
    disjoint(train, holdout)
    for dataset in (train, holdout):
        if out == dataset or dataset in out.parents or out in dataset.parents:
            raise ValueError('输出目录须与照片目录分开')
    out.mkdir(parents=True, exist_ok=False)
    train_pairs, holdout_pairs = (base.pairs_from(root) for root in (train,holdout))
    inventories = [base.build_file_manifest(root, pairs, args.size) for root,pairs in
                   ((train,train_pairs),(holdout,holdout_pairs))]
    check_hashes(inventories[0][0], inventories[1][0])
    for label, (entries, digest) in zip(('training','holdout'), inventories):
        dump(out/(label+'_manifest.json'), {'images':entries,'sha256':digest})
    cv2.setNumThreads(1)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(screen_pair, train_pairs))
    rejected = set(args.exclude)
    if rejected - {pair_id for pair_id,_,_ in train_pairs}:
        raise ValueError('Invalid --exclude ID')
    for row in rows:
        if row['pair'] in rejected:
            row['reasons'].append('手动排除；原因记入采集记录')
            row['use'] = False
    survivors = {r['pair'] for r in rows if r['use']}
    selected = [p for p in train_pairs if p[0] in survivors]
    cells = {tuple(cell) for r in rows if r['use'] for cell in r['occupied']}
    ctx = dict(training_dataset=str(train), holdout_dataset=str(holdout),
               training_manifest_sha256=inventories[0][1], holdout_manifest_sha256=inventories[1][1],
               square_size_m=args.square_mm/1000, camera_order=ORDER, pattern=list(base.PATTERN),
               left_dir_is=args.left_dir_is, min_train=args.min_train, min_holdout=args.min_holdout)
    dump(out/'screening.json', dict(rows=rows, selected=len(selected), holdout_pairs=len(holdout_pairs),
        missing_grid_cells=[[s,x,y] for s in ('left','right') for y in range(3) for x in range(3) if (s,x,y) not in cells],
        elapsed_s=time.perf_counter()-start, **ctx))
    if len(selected)<args.min_train or len(holdout_pairs)<args.min_holdout:
        raise ValueError(f'有效训练 {len(selected)}/{args.min_train} 对，留出 {len(holdout_pairs)}/{args.min_holdout} 对。详见 screening.json')
    dump(out/'matlab_request.json', dict(output=str(out), size=list(args.size), square_mm=args.square_mm,
        radial=args.radial, ids=[i for i,_,_ in selected], left=[str(l) for _,l,_ in selected],
        right=[str(r) for _,_,r in selected], **ctx))
    return out


def export(out, baseline_min_mm, baseline_max_mm):
    cfg = json.loads((out/'matlab_request.json').read_text(encoding='utf-8'))
    raw = json.loads((out/'matlab_raw.json').read_text(encoding='utf-8'))
    params = {k: np.asarray(raw[k], np.float64) for k in ('K_l','D_l','K_r','D_r','R','T')}
    params['T'] = params['T'].reshape(3,1)
    for k, v in params.items():
        if not np.isfinite(v).all():
            raise ValueError(f'Invalid {k}')
    rot = params['R']
    if not np.allclose(rot.T@rot,np.eye(3),atol=1e-5) or np.linalg.det(rot)<.999:
        raise ValueError('Invalid stereo rotation')
    used = raw['used_ids']
    if len(used) < cfg['min_train'] or len(set(used)) != len(used) or not set(used) <= set(cfg['ids']):
        raise ValueError('Invalid MATLAB training pair IDs')
    length = float(np.linalg.norm(params['T']))
    if not baseline_min_mm <= 1000*length <= baseline_max_mm:
        raise ValueError(f'基线 {length*1000:.3f} mm 不在筛查区间。检查格长单位、配对、覆盖和姿态。')
    if list(raw['image_size']) != list(cfg['size']):
        raise ValueError('MATLAB and input image sizes differ')
    size = tuple(cfg['size'])
    values = cv2.stereoRectify(params['K_l'],params['D_l'],params['K_r'],params['D_r'],size,
                               rot,params['T'],flags=cv2.CALIB_ZERO_DISPARITY,alpha=0)
    params.update(dict(zip(('R1','R2','P1','P2','Q','roi1','roi2'), map(np.asarray,values))))
    p1,p2 = params['P1'],params['P2']
    if abs(p2[1,3])>1e-8 or p1[0,3]-p2[0,3]<=0 or not np.isclose((p1[0,3]-p2[0,3])/p1[0,0],length):
        raise ValueError('期望物理左目到右目为水平正视差，检查相机顺序、旋转、平移')
    params.update(image_size=np.asarray(size), square_size_m=np.asarray(cfg['square_size_m']))
    base.set_board(cfg['pattern'],cfg['square_size_m']*1000,cfg['left_dir_is'])
    params.update(pattern=np.asarray(base.PATTERN), swap_dirs=np.asarray(base.SWAP_DIRS))
    screen = json.loads((out/'screening.json').read_text(encoding='utf-8'))
    evaluations = base.evaluate(params, [row for row in screen['rows'] if row['pair'] in used])
    tilts = [row['board_tilt_deg'] for row in evaluations['pairs']]
    distances = [row['board_origin_z_m'] for row in evaluations['pairs']]
    coverage = dict(missing_grid_cells=screen['missing_grid_cells'],
        tilt_p90_deg=float(np.percentile(tilts,90)),
        origin_depth_p10_p90_m=np.percentile(distances,[10,90]).tolist())
    dump(out/'training_geometry.json', dict(coverage=coverage,pairs=evaluations['pairs']))
    if coverage['tilt_p90_deg'] < 12.:
        raise ValueError('棋盘姿态过于接近正面，请补拍俯仰和左右倾斜图；查看 training_geometry.json')
    base.export(params, out, ORDER)
    report = dict(method='MATLAB -> OpenCV', baseline_m=length, status='candidate_pending_holdout_and_metric',
        baseline_sanity_interval_mm=[baseline_min_mm,baseline_max_mm], matlab_version=raw['matlab_version'],
        mean_reprojection_error_matlab_px=raw['mean_reprojection_px'], per_pair_rms_columns=['pair','left_px','right_px'],
        per_pair_rms=raw['per_pair'], radial_coefficients=raw['radial'], used_ids=raw['used_ids'],
        training_manifest_sha256=cfg['training_manifest_sha256'], holdout_manifest_sha256=cfg['holdout_manifest_sha256'],
        matlab_elapsed_s=raw['matlab_elapsed_s'], coverage=coverage)
    (out/'calibration_report.yaml').write_text(yaml.safe_dump(report,sort_keys=False),encoding='utf-8')
    return report


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    sub=cli.add_subparsers(dest='action',required=True)
    p=sub.add_parser('prepare')
    for name in ('train','holdout','output'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--size',type=int,nargs=2)
    p.add_argument('--pattern',type=int,nargs=2,help='Inner corners W H')
    p.add_argument('--square-mm',type=float)
    p.add_argument('--left-dir-is',choices=('physical_left','physical_right'))
    p.add_argument('--min-train',type=int,default=50)
    p.add_argument('--min-holdout',type=int,default=15)
    p.add_argument('--workers',type=int,default=4)
    p.add_argument('--exclude', type=int, nargs='*', default=[], help='Confirmed bad training pair IDs')
    p.add_argument('--radial',type=int,choices=(2,3),default=2)
    p=sub.add_parser('export')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--baseline-mm',type=float,nargs=2,help='Explicit screening interval from the camera reference')
    p=sub.add_parser('fit')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--matlab',default='matlab')
    args=cli.parse_args()
    if args.action=='prepare':
        missing = [field for field in ('size','pattern','square_mm','left_dir_is') if getattr(args,field) is None]
        if missing:
            cli.exit(3, 'Missing: ' + ', '.join('--'+field.replace('_','-') for field in missing) + '\n')
        if args.min_train < 50 or args.min_holdout < 15:
            cli.error('Minimum dataset gates are 50 training pairs and 15 holdout pairs')
        print(json.dumps({key: {'value': getattr(args,key), 'source':'user'} for key in ('size','pattern','square_mm','left_dir_is')},ensure_ascii=False),flush=True)
        if not np.isfinite(args.square_mm) or args.square_mm<=0 or min(args.size)<64 or args.workers<1:
            cli.error('Invalid checker size, image dimensions or workers')
        print(prep(args))
    elif args.action=='fit':
        output=args.output.resolve()
        request = json.loads((output/'matlab_request.json').read_text(encoding='utf-8'))
        missing = [field for field in ('pattern','left_dir_is','min_train') if field not in request]
        if missing:
            cli.exit(3, 'Run prepare first with explicit board and camera details. Missing: '+', '.join(missing)+'\n')
        if (output/'matlab_raw.json').exists() or (output/'stereo_calibration.mat').exists():
            cli.error('Fit output already exists. Prepare a new run directory for a fresh fit.')
        quote=lambda p: str(p).replace("'","''")
        subprocess.run([args.matlab,'-batch',f"addpath('{quote(HERE)}'); fit_matlab('{quote(output/'matlab_request.json')}')"],check=True)
    else:
        if args.baseline_mm is None:
            cli.exit(3, 'Missing --baseline-mm MIN MAX\n')
        if not (0<args.baseline_mm[0]<args.baseline_mm[1]<np.inf):
            cli.error('Invalid baseline screen interval')
        report = export(args.output.resolve(),*args.baseline_mm)
        baseline_mm = report['baseline_m']*1000
        reprojection = report['mean_reprojection_error_matlab_px']
        print(f'Candidate: baseline={baseline_mm:.4f} mm, MATLAB mean error={reprojection:.4f} px')


if __name__=='__main__':
    main()