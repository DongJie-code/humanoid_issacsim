#!/usr/bin/env python3
"""Run an original task demo with three RGB views, geometric lidar and telemetry."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integrations.upstream.native_catalog import REFERENCE_ROOT


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',required=True,choices=['hmg','arena','eval_pipe','eval_nut','factory'])
    p.add_argument('--output-dir',type=Path)
    p.add_argument('--dashboard-port',type=int,default=8765)
    p.add_argument('--hold-seconds',type=float,default=30)
    p.add_argument('--fast',action='store_true',help='Disable wall-clock pacing')
    args,extra=p.parse_known_args()
    if args.hold_seconds<0:p.error('--hold-seconds must be nonnegative')
    output=(args.output_dir or ROOT/'outputs/native_sensor_demos'/
            (datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+args.source)).resolve()
    python=os.environ.get('MUJOCO_PYTHON',str(REFERENCE_ROOT/'.conda-mujoco/bin/python')) if args.source=='hmg' else os.environ.get('UNITREE_PYTHON','/home/arts/anaconda3/envs/unitree_sim_env/bin/python')
    if args.source.startswith('eval_'):
        dataset={'eval_pipe':'exhaust_pipe_demo_0.hdf5','eval_nut':'nut_pouring_demo_0.hdf5'}[args.source]
        command=[python,str(ROOT/'tools/record_eval_trajectory.py'),'--dataset',str(REFERENCE_ROOT/'eval'/dataset),'--profile','smooth','--time-scale','1.5']
    else:command=[python,str(ROOT/'tools/record_native_demo.py')]
    command+=['--source',args.source,'--record-dir',str(output),'--sensor-dashboard',
              '--dashboard-port',str(args.dashboard_port),'--dashboard-hold-seconds',str(args.hold_seconds)]
    if not args.fast:command+=['--realtime']
    command+=extra
    print(f'传感器界面：http://127.0.0.1:{args.dashboard_port}\n输出目录：{output}',flush=True)
    env=dict(os.environ)
    env.setdefault('MUJOCO_GL','egl')
    for key,value in [('OMP_NUM_THREADS','4'),('OPENBLAS_NUM_THREADS','1'),('MKL_NUM_THREADS','4')]:env.setdefault(key,value)
    return subprocess.call(command,cwd=ROOT,env=env)


if __name__=='__main__':raise SystemExit(main())
