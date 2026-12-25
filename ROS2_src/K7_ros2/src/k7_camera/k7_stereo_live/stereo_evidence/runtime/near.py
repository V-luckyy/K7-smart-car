from pathlib import Path

import cv2 as cv, numpy as np, yaml, argparse, json

import live_detail as ld
from depth_pointcloud import load_camera

from depth_engine import StereoDepth, DepthSettings, support_mask

from params import load_config, depth_settings

def trim_right(engine,camera,trim):
    p=engine.projections[1].copy()
    p[1,2]+=trim*engine.size[1]/540
    maps=cv.initUndistortRectifyMap(camera['K'],camera['D'],camera['R'],p,engine.size,cv.CV_32FC1)
    engine.maps[1]=cv.convertMaps(*maps,cv.CV_16SC2)
    engine.support[1]=support_mask(maps,engine.original_size,engine.settings.block)

def setup(config):
    doc,_=load_config(argparse.ArgumentParser(),Path(config),'capture','depth',announce=False)
    settings=depth_settings(doc['depth'])
    cv.setNumThreads(doc['depth']['threads'])
    sizes,cams=zip(*(load_camera(Path(__file__).resolve().parents[1]/(s+'.yaml')) for s in ('left','right')))
    if sizes[0] != sizes[1] or sizes[0] != tuple(doc['capture']['eye_size']):
        raise ValueError('Calibration resolution mismatch')
    return cams,sizes[0],settings

def build(config):
    cams,size,s=setup(config)
    checker=StereoDepth(cams,size,DepthSettings(scale=.5,geometry_only=True))
    engine=ld.DetailDepth(cams,size,s)
    shift=float(yaml.safe_load(Path(config).read_text())['bench']['right_trim_px'])
    # Only the measured lab offset is allowed beyond the original bench limit.
    if not (abs(shift)<=1.75 or shift==2.45): raise ValueError('Check camera mounting')
    for obj in (checker,engine): trim_right(obj,cams[1],shift)
    engine.prepare_support()
    return engine,checker,shift

def check(checker,*pair):
    report=ld.refined_geometry(checker,*pair)
    if report['status']=='pass' and (abs(report['vertical_median_px'])>.60 or
        report['vertical_spread_px']>.60 or report['grid_cells']<4 or report['match_count']<40):
        report['status']='trim_unconfirmed'
    return report
