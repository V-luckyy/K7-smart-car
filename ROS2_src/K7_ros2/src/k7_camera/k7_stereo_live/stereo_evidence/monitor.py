"""Read the running viewer's health endpoint. No capture files are saved."""
import json, time, statistics, collections, sys
from pathlib import Path
from urllib.request import urlopen
duration = float(sys.argv[2])
rows = []
start = time.monotonic()
while time.monotonic()-start < duration:
    with urlopen('http://127.0.0.1:18905/health.json', timeout=2) as f:
        s=json.load(f)
    if not rows or rows[-1]['sequence'] != s['sequence']:
        rows.append(s)
    time.sleep(.036)
elapsed=time.monotonic()-start
def stats(values):
    v=sorted(values)
    return dict(mean=round(statistics.mean(v),3),p95=round(v[int(.95*(len(v)-1))],3))
out=dict(seconds=elapsed, samples=len(rows), status=collections.Counter(r['status'] for r in rows),
         received_hz=len(rows)/elapsed, compute_ms=stats([r['times']['compute_ms'] for r in rows]),
         read_to_jpeg_ms=stats([r['age_at_encode_ms'] for r in rows]),
         points=stats([r['published_valid_pixels'] for r in rows]))
for k in ('fps','valid_fps','cpu_pct'):
    out[k]=stats([r['performance'][k] for r in rows if r.get('performance')])
if 'temporal' in rows[0]:
    out['temporal_ms']=stats([r['times']['temporal_ms'] for r in rows])
    out['temporal_pixels']=stats([r['temporal']['blended'] for r in rows])
    if 'full' in rows[-1]['temporal']:
        for key in ('full','mean_history','blended'):
            out[key]=stats([r['temporal'][key] for r in rows if key in r['temporal']])
    out['reset']=collections.Counter(r['temporal']['reset'] for r in rows)
if 'recovery' in rows[-1]:
    for key in ('base','added','candidates','dark','weak','base_box','added_box','verify_ms'):
        v=[r['recovery'][key] for r in rows if 'recovery' in r and r['status']=='available']
        if v: out[key]=stats(v)
print(out)
dest=Path(__file__).parent / (sys.argv[1]+'.json')
assert dest.parent.resolve()==Path(__file__).resolve().parent
dest.write_text(json.dumps(out,indent=2))
