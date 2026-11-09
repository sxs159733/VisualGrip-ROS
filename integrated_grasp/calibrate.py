#!/usr/bin/env python3
"""Rigid registration from matched 3-D points. No hardware access."""
import argparse
import json
from pathlib import Path
import numpy as np
from kinematics import validate_transform


def fit(source, target):
    a,b = np.asarray(source,dtype=float),np.asarray(target,dtype=float)
    if a.ndim!=2 or a.shape[1]!=3 or a.shape!=b.shape or len(a)<3 or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('Need >=3 finite matching Nx3 points')
    ac,bc = a-a.mean(0),b-b.mean(0)
    for v in (ac,bc):
        singular=np.linalg.svd(v,compute_uv=False)
        if singular[0]<.02 or singular[1]<.01*singular[0]:
            raise ValueError('Points too close or nearly collinear; use widely separated points')
    u,_,vt=np.linalg.svd(ac.T@bc)
    d=np.eye(3);d[2,2]=np.linalg.det(vt.T@u.T)
    t=np.eye(4);t[:3,:3]=vt.T@d@u.T;t[:3,3]=b.mean(0)-t[:3,:3]@a.mean(0)
    return validate_transform(t)


def residual(t,a,b):
    a,b=np.asarray(a,float),np.asarray(b,float)
    if a.ndim!=2 or a.shape[1]!=3 or a.shape!=b.shape or not len(a) or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('Invalid independent check points')
    return np.linalg.norm(a@t[:3,:3].T+t[:3,3]-b,axis=1)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('points',type=Path)
    p.add_argument('--kind',choices=['camera','base'],default='camera')
    p.add_argument('--base-prefix',choices=['right','left'])
    p.add_argument('--config',type=Path,default=Path(__file__).parent/'config/integration.json')
    p.add_argument('--max-error-mm',type=float,default=3)
    p.add_argument('--apply',action='store_true',help='Apply only when independent checks pass; restart integrated application afterward')
    args=p.parse_args(); data=json.loads(args.points.read_text())
    if data['unit'] not in ('mm','m'):raise ValueError('unit must be mm or m')
    scale=.001 if data['unit']=='mm' else 1
    a,b=[np.asarray(data[k],float)*scale for k in ('camera_points','parent_points')]
    t=fit(a,b); train=residual(t,a,b)
    check=residual(t,np.asarray(data['check_camera_points'])*scale,np.asarray(data['check_parent_points'])*scale)
    if len(check)<3: raise ValueError('Use at least three independent check points')
    good=bool(np.isfinite(args.max_error_mm) and args.max_error_mm>0 and max(max(train),max(check))*1000<=args.max_error_mm)
    report={'parent':data['parent'],'parent_from_camera':t.tolist(),'train_rms_mm':float(np.sqrt(np.mean(train**2))*1000),
            'check_errors_mm':(check*1000).tolist(),'passed':good,'source':str(args.points.resolve())}
    report_path=args.points.with_suffix('.report.json');report_path.write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps(report,indent=2,ensure_ascii=False))
    if args.apply:
        if not good:raise ValueError('Independent checks failed; configuration was not changed')
        config=json.loads(args.config.read_text())
        if args.kind=='camera':
            config['camera'].update({k:report[k] for k in ('parent','parent_from_camera','source')});config['camera']['verified']=True
        else:
            if not args.base_prefix or data['parent']!='world':raise ValueError('Base calibration requires --base-prefix and parent=world')
            config['base_placements'][args.base_prefix]={'verified':True,'source':report['source'],'world_from_base':t.tolist()}
        args.config.with_suffix('.json.bak').write_text(args.config.read_text())
        args.config.write_text(json.dumps(config,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':main()
