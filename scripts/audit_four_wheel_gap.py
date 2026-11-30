#!/usr/bin/env python3
"""Audit actual new manoeuvres in a fixed three-seed, 10% heavy stress run.

Reports observations, not a proof of safety; fixture tests cover heavy
manoeuvres even when none occur naturally in this short sample.
"""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'python-simulation/simulation'))
import json, math
from collections import Counter
from python_simulation.python_sim import LeVanLuongSimulator
from python_simulation.vehicle_geometry import polygons_overlap
counts=Counter(); max_error=0.0; samples=0; events=[]
for seed in (1,3,9):
 s=LeVanLuongSimulator(seed=seed,heavy_ratio=.1,gap_seek_car=True,gap_seek_heavy=True,gap_seek_junction=True)
 for tick in range(750):
  before={v.creation_id:(v.position,v.current_lateral_shift) for v in s.vehicles}
  s.step(1)
  for v in s.vehicles:
   if v.gap_path is None or v.road != v.gap_path.road:continue
   samples+=1
   err=abs(v.current_lateral_shift-v.gap_path.shift(v.position));max_error=max(max_error,err)
   if err>1e-6:
    counts['path_mismatch']+=1
    if len(events)<10:events.append((seed,tick,v.creation_id,'path',err))
   prev=before.get(v.creation_id)
   if prev and abs(v.position-prev[0])<1e-9 and abs(v.current_lateral_shift-prev[1])>1e-8:counts['sliding']+=1
   body=s._body_polygons(v)
   for o in s.vehicles:
    if o is v:continue
    if abs(o.position-v.position)>30 and o.road==v.road:continue
    if any(polygons_overlap(a,b) for a in body for b in s._body_polygons(o)):
     counts['overlap_samples']+=1
     if len(events)<10:events.append((seed,tick,v.creation_id,o.creation_id,'overlap'))
 counts.update({str(k):v for k,v in s.four_wheel_gap.counts.items()})
print(json.dumps({'samples':samples,'counts':dict(counts),'max_path_error':max_error,'examples':events},indent=2))
