#!/usr/bin/env python3
"""Read a robust 3-D camera point from the last organized capture; no device access."""
import argparse
import json
from pathlib import Path
import struct
import numpy as np
p=argparse.ArgumentParser(description=__doc__);p.add_argument('u',type=int);p.add_argument('v',type=int);p.add_argument('--radius',type=int,default=2);args=p.parse_args()
path=Path(__file__).parent/'runtime/capture.bin'
with path.open('rb') as f:
    magic,m,b,n=struct.unpack('<4I',f.read(16))
    if magic!=0x31434756 or m>65536 or b>150000000 or n>20000000:raise ValueError('Invalid capture')
    meta=json.loads(f.read(m));f.seek(b,1)
    cloud=np.frombuffer(f.read(n*24),dtype='<f8').reshape(meta['cloud_height'],meta['cloud_width'],3)
u,v,r=args.u,args.v,args.radius
if not 0<=u<meta['cloud_width'] or not 0<=v<meta['cloud_height'] or not 0<=r<=20:raise ValueError('Pixel or radius out of range')
points=cloud[max(0,v-r):v+r+1,max(0,u-r):u+r+1].reshape(-1,3)
points=points[np.isfinite(points).all(1)&(points[:,2]>0)]
if len(points)<3:raise ValueError('Not enough valid depth points; choose a feature on a flat surface')
print(json.dumps({'pixel':[u,v],'camera_point_mm':np.median(points,axis=0).tolist(),'valid_samples':len(points),'note':'Do not average across object edges or the 35 mm gap'}))
