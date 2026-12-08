"""Repository-owned controller contracts; discovery does not import optional solvers."""
from pathlib import Path
import importlib
import json
import math

def catalog():
    return {p.parent.name:json.loads(p.read_text()) for p in sorted((Path(__file__).parent/'algorithms').glob('*/manifest.json'))}

def check_params(spec, values):
    for key,value in values.items():
        field=spec['parameters'].get(key)
        if field is None or type(value) not in (int,float) or not math.isfinite(value) or not field['min']<=value<=field['max']:
            raise ValueError('算法参数无效：'+key)
        if field.get('type')=='integer' and type(value)!=int: raise ValueError('需要整数：'+key)
    return {k:(v if spec['parameters'][k].get('type')=='integer' else float(v)) for k,v in values.items()}

def implementation(name):
    spec=catalog()[name]
    for module in spec['dependencies']: importlib.import_module(module)
    return getattr(importlib.import_module('k7_control.algorithms.'+name), spec['entry'])
