"""Registered Go2 native-SDK simulation driver for the existing project launcher."""
import argparse
import os
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'infrastructure/go2_edu_sim'))
from bridge import main
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--model',required=True)
    p.add_argument('--record-dir',type=Path,required=True)
    p.add_argument('--run-seconds',type=float,required=True)
    p.add_argument('--evaluation-manifest',default=None)
    p.add_argument('--seed',type=int,default=1)
    a=p.parse_args()
    domain=os.environ['ROS_DOMAIN_ID']
    args=['--model',a.model,'--domain',domain,'--seconds',str(a.run_seconds),
          '--seed',str(a.seed),'--receipt',str(a.record_dir/'sdk_receipt.json')]
    if a.evaluation_manifest:args+=['--evaluation-manifest',a.evaluation_manifest]
    sys.argv=[sys.argv[0],*args]
    main()
