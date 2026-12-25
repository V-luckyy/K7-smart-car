"""K7 live depth: original calibration, temporal10 plus current stereo evidence."""
import sys, time
from pathlib import Path
from queue import SimpleQueue
from evidence import Evidence,CFG
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/'runtime'))
from temporal import Temporal
import viewer_core as viewer
from viewer_http import camera

def main():
    denoise=Temporal(lambda:camera['projection'])
    audit=None
    if '--audit' in sys.argv:
        sys.argv.remove('--audit')
        from comparison import Comparison
        audit=Comparison()
    old_build,old_publish,old_save=viewer.build,viewer.publish,viewer.save_pair
    pending=SimpleQueue()
    verifier=None

    def build(config):
        nonlocal verifier
        engine,checker,trim=old_build(config)
        verifier=Evidence(engine)
        compute=engine.compute
        def measure(left,right):
            result=compute(left,right)
            rect,dl,dr,d,conf,lr,xyz,valid,_=result
            # The original worker submits exactly one ordered publish per compute.
            pair=(left,right) if audit is not None and audit.active else None
            pending.put((id(xyz),dl,d,conf,lr,pair))
            return result
        engine.compute=measure
        return engine,checker,trim

    def publish(seq,captured,raw_left,rect,xyz,valid,near,far,status):
        key,dl,d,conf,lr,pair=pending.get_nowait()
        if key!=id(xyz):
            raise RuntimeError('Mismatched stereo frame')
        ok=status['status']=='available'
        start=time.monotonic()
        stats=verifier.apply(captured,rect,xyz,valid,dl,d,conf,lr,ok)
        mid=time.monotonic()
        stats['verify_ms']=(mid-start)*1000
        status['recovery']=stats
        status['match_policy']=CFG
        status['published_valid_pixels']=stats['base']+stats['added']
        status['pixels']['verified']=status['published_valid_pixels']
        status['roi_pixels']['verified']=stats['base_box']+stats['added_box']
        output,info=denoise.apply(captured,rect[0],xyz,valid,ok)
        status['temporal']=info
        times=status['times'].copy()
        times['stereo_ms']=times['compute_ms']
        times['recheck_ms']=stats['verify_ms']
        times['temporal_ms']=(time.monotonic()-mid)*1000
        times['compute_ms']+=times['recheck_ms']+times['temporal_ms']
        status['times']=times
        old_publish(seq,captured,raw_left,rect,output,valid,near,far,status)
        if audit is not None and audit.active and pair is not None:
            audit.add(pair,seq,captured,ok,stats,xyz,output,valid,lr,conf,old_build)

    def save_raw(root,*args):
        old_save(HERE/'results'/'raw_pairs',*args)

    viewer.build,viewer.publish,viewer.save_pair=build,publish,save_raw
    try:
        viewer.main()
    finally:
        viewer.build,viewer.publish,viewer.save_pair=old_build,old_publish,old_save

if __name__=='__main__':
    main()
