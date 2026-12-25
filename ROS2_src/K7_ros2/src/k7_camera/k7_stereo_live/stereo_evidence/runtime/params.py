"""Read explicit, attributed camera and matching parameters for K7."""
import json
from math import isfinite
from pathlib import Path

import yaml


def number(v, lo, hi):
    return type(v) in (int, float) and isfinite(v) and lo <= v <= hi


def integer(v, lo, hi):
    return type(v) is int and lo <= v <= hi


SPECS = {
    'capture': {
        'eye_size': lambda v: isinstance(v, list) and len(v) == 2 and all(integer(x, 64, 8192) for x in v),
        'left_half': lambda v: v in ('left', 'right'),
        'fourcc': lambda v: v in ('MJPG', 'YUYV'),
        'fps': lambda v: number(v, 1, 240),
    },
    'depth': {
        'near_m': lambda v: number(v, .1, 65.535),
        'far_m': lambda v: number(v, .1, 65.535),
        'scale': lambda v: number(v, .125, 1),
        'block': lambda v: integer(v, 3, 21) and v % 2 == 1,
        'lr_px': lambda v: number(v, .01, 4),
        'confidence': lambda v: number(v, 0, 255),
        'texture_window': lambda v: integer(v, 3, 31) and v % 2 == 1,
        'texture': lambda v: number(v, 0, 255),
        'filter': lambda v: v in ('wls', 'lr', 'auto'),
        'normalize_exposure': lambda v: type(v) is bool,
        'threads': lambda v: integer(v, 1, 32),
    },
    'budget': {
        'target_error_mm': lambda v: number(v, .001, 65535),
        'target_fps': lambda v: number(v, .1, 240),
    },
}


def field_config(parser):
    parser.add_argument('--config', type=Path, help='K7 YAML with explicit values, sources and reasons')


def load_config(parser, path, *groups, announce=True):
    if path is None:
        parser.exit(3, 'Missing --config\n')
    try:
        document = yaml.safe_load(path.read_text(encoding='utf-8-sig'))
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        parser.exit(3, f'Cannot read configuration: {exc}\n')
    errors, effective, values = [], {}, {}
    for group in groups:
        entries = document.get(group) if isinstance(document, dict) else None
        if not isinstance(entries, dict):
            entries = {}
        values[group] = {}
        for name, valid in SPECS[group].items():
            field = f'{group}.{name}'
            record = entries.get(name)
            if not isinstance(record, dict) or record.get('value') is None:
                errors.append(f'{field}: missing value/source/reason')
                continue
            value, source, reason = (record.get(k) for k in ('value', 'source', 'reason'))
            if not valid(value) or source not in ('user', 'measured', 'derived') or not isinstance(reason, str) or not reason.strip():
                errors.append(f'{field}: invalid value/source/reason')
                continue
            effective[field] = record
            values[group][name] = value
    if 'depth' in values and not errors and values['depth']['near_m'] >= values['depth']['far_m']:
        errors.append('depth.near_m must be smaller than depth.far_m')
    if errors:
        parser.exit(3, '\n'.join(errors) + '\n')
    if announce:
        print(json.dumps({'effective_settings': effective}, ensure_ascii=False), flush=True)
    return values, effective


def check_eye_size(parser, size, capture):
    if tuple(size) != tuple(capture['eye_size']):
        parser.exit(3, f'Calibration eye size {size} differs from capture.eye_size {capture["eye_size"]}\n')


def depth_settings(values):
    from depth_engine import DepthSettings
    return DepthSettings(scale=values['scale'], near_m=values['near_m'], far_m=values['far_m'],
                         block=values['block'], lr_px=values['lr_px'], confidence=values['confidence'],
                         texture=values['texture'], texture_window=values['texture_window'], use_wls=values['filter'] != 'lr',
                         allow_fallback=values['filter'] == 'auto',
                         normalize_exposure=values['normalize_exposure'])
