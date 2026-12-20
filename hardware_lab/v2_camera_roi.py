#!/usr/bin/env python3
"""Offline ROI/resizing cost on simulator-rendered calibrated camera frames.

Uses the existing isolated camera benchmark to acquire real rendered JPEGs and
camera timestamps. ROI selection is fixed, never derived from evaluation truth.
Detection of a tag is not an accepted localization fix or a match result.
"""
import argparse
import hashlib
import json
from pathlib import Path
import statistics
import sys
import time

import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'validation'))
import benchmark_match_aruco as bench


def evaluate(image, truth, calibration, dictionary, params):
    height,width=image.shape[:2]
    x0,x1=width//4,3*width//4
    y0,y1=height//4,3*height//4
    start=time.perf_counter(); roi=image[y0:y1,x0:x1]; roi_ms=(time.perf_counter()-start)*1000
    start=time.perf_counter(); resized=cv2.resize(image,(width//2,height//2),interpolation=cv2.INTER_AREA); resize_ms=(time.perf_counter()-start)*1000
    modes={'full':(image,0,0,1.0,0.0), 'fixed_centre_roi':(roi,x0,y0,1.0,roi_ms),
           'downsample_half':(resized,0,0,2.0,resize_ms)}
    result={}
    for name,(view,ox,oy,scale,preprocess_ms) in modes.items():
        timings=[]; ids_out=[]; corners_out=[]
        for _ in range(3):
            start=time.perf_counter()
            corners,ids,_=bench.detect(view,dictionary,params)
            timings.append((time.perf_counter()-start)*1000)
            ids_out=[] if ids is None else ids.ravel().tolist()
            corners_out=[(c.reshape(4,2)*scale+[ox,oy]).tolist() for c in corners]
        result[name]={'width':int(view.shape[1]),'height':int(view.shape[0]),
                      'ids':ids_out,'corners_full_px':corners_out,
                      'detection_ms':timings,'median_detection_ms':statistics.median(timings),'preprocess_ms':preprocess_ms}
    return {'size_px':[width,height], 'intrinsic_matrix':np.asarray(calibration.intrinsic_matrix).tolist(),
            'distortion_coefficients':list(calibration.distortion_coefficients or []), 'modes':result,
            'corner_rmse_px':[], 'translation_error_m':[]}


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--out',required=True); p.add_argument('--count',type=int,default=5)
    a=p.parse_args(); root=Path(a.out); root.mkdir(parents=True,exist_ok=False)
    bench.evaluate=evaluate
    results=[]
    for profile in ('legacy','hawkeye_reference'):
        for scenario in ('central_stationary','central_degraded','central_occluded'):
            print('START',profile,scenario,flush=True)
            run=bench.run(profile,scenario,a.count)
            results.append(run)
            (root/'frames.json').write_text(json.dumps(results,indent=2))
            print('DONE',profile,scenario,flush=True)
    manifest={'revision':__import__('subprocess').check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
              'script_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'benchmark_sha256':hashlib.sha256((ROOT/'validation/benchmark_match_aruco.py').read_bytes()).hexdigest(),
              'profiles':['legacy','hawkeye_reference'],'scenarios':['central_stationary','central_degraded','central_occluded'],
              'roi':'fixed central 50% x 50%, no ground truth used to select ROI',
              'note':'same acquisition image per processing mode; tag detections only, not estimator or pose error; processing times include separately measured preprocessing but exclude decoding and transmission'}
    (root/'manifest.json').write_text(json.dumps(manifest,indent=2))

if __name__=='__main__': main()
