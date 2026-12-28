"""Supervisor wiring from aligned cloud batches to the agent FastDEM CLI."""
import hashlib,json,subprocess,tempfile
from pathlib import Path
import numpy as np
from robot_runtime import Result
from robot_runtime.adapter_support import resource
PIN='ce73b676f75c5f436333e5966762444124c5b241'
def build_map(session,goal,build_receipt,config=None):
    rec=resource(session,build_receipt);j=json.loads(rec.read_text());binary=resource(session,j['binary'])
    if j['source_commit']!=PIN or hashlib.sha256(binary.read_bytes()).hexdigest()!=j['binary_sha256']:return Result('rejected',reason='FastDEM build receipt mismatch')
    cfg=dict(config or {});width=float(cfg.get('width_m',8));height=float(cfg.get('height_m',8));cell=float(cfg.get('cell_m',.08))
    if not 0<cell<=1 or not 2*cell<=min(width,height)<=max(width,height)<=24:return Result('rejected',reason='map size out of bounds')
    if width*height/cell**2>250000:return Result('rejected',reason='map too large')
    with tempfile.TemporaryDirectory(prefix='cap-map-',dir=session.workspace/'work') as td:
        inp=Path(td)/'scans.txt';out=Path(td)/'grid.csv'
        with inp.open('w') as f:
            f.write(str(len(goal['frames']))+'\n')
            for frame in goal['frames']:
                a=np.asarray(frame['xyz'],float);f.write(str(len(a))+'\n');np.savetxt(f,a,fmt='%.7g')
        p=subprocess.run([str(binary),str(inp),str(out),str(width),str(height),str(cell)],capture_output=True,text=True,timeout=float(cfg.get('seconds',15)))
        if p.returncode:return Result('unknown',reason='FastDEM CLI failed')
        data=np.atleast_1d(np.genfromtxt(out,names=True,delimiter=','))
    x=np.unique(data['x']);y=np.unique(data['y']);i=np.searchsorted(x,data['x']);k=np.searchsorted(y,data['y'])
    h=np.full((len(x),len(y)),np.nan);h[i,k]=data['height']
    obstacle=np.zeros(h.shape,bool);obstacle[i,k]=(data['high']-data['low'])>float(cfg.get('max_vertical_spread_m',.19))
    if not np.isfinite(h).any():return Result('degraded',reason='no observed support heights')
    value=dict(frame=goal['frame'],epoch=goal['epoch'],stamp_ns=goal['stamp_ns'],x=x.tolist(),y=y.tolist(),height=np.where(np.isfinite(h),h,None).tolist(),obstacle=obstacle.tolist())
    return Result('effective',value,'observed grid; unknown cells retained')
