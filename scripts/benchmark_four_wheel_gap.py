#!/usr/bin/env python3
"""Serial, paired-demand benchmark; does not change signal timing or rewards."""
import argparse
import hashlib
import os
import json
from pathlib import Path
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'python-simulation/simulation'))
from python_simulation.python_sim import LeVanLuongSimulator, DT
from python_simulation.demand import generate_demand


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--seeds',type=int,default=10)
    p.add_argument('--seconds',type=float,default=300)
    p.add_argument('--flow',type=float,default=2400)
    p.add_argument('--heavy',type=float,default=.03)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.seeds<1 or a.seconds<=0:p.error('positive seeds and seconds required')
    try:
        os.nice(10)
    except (AttributeError, OSError):
        pass
    source_dir=ROOT/"python-simulation/simulation/python_simulation"
    source_hashes={path.name:hashlib.sha256(path.read_bytes()).hexdigest()
                   for path in source_dir.glob("*.py")}
    rows=[]
    variants={'baseline':{},'car':{'gap_seek_car':True},'heavy':{'gap_seek_heavy':True},
              'both':{'gap_seek_car':True,'gap_seek_heavy':True},
              'junction':{'gap_seek_car':True,'gap_seek_heavy':True,'gap_seek_junction':True}}
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='gama-gap-demand-') as td:
        for seed in range(1,a.seeds+1):
            demand=Path(td)/'demand.csv'
            generate_demand(demand,seed,round(a.seconds/DT),flow_per_approach=a.flow,heavy_ratio=a.heavy)
            digest=hashlib.sha256(demand.read_bytes()).hexdigest()
            for name,flags in variants.items():
                sim=LeVanLuongSimulator(seed=seed,demand_file=demand,heavy_ratio=a.heavy,**flags)
                begin=time.perf_counter()
                snap=sim.step(round(a.seconds/DT))
                row={'seed':seed,'variant':name,'demand_sha256':digest,
                     'wall_seconds':time.perf_counter()-begin,**snap,
                     'gap_counts':{f'{k[0]}:{k[1]}':n for k,n in sim.four_wheel_gap.counts.items()}}
                rows.append(row)
                a.output.write_text(json.dumps({'seconds':a.seconds,'flow':a.flow,'heavy':a.heavy,'source_hashes':source_hashes,'rows':rows},indent=2)+'\n')
                print(seed,name,snap['passed'],snap['queue_time_integral'],row['gap_counts'],flush=True)

if __name__=='__main__':main()
