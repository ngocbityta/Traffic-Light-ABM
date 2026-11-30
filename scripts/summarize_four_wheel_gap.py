#!/usr/bin/env python3
"""Summarize complete paired benchmark rows, retaining censored active vehicles."""
import argparse
from collections import defaultdict
import json
import random
import statistics


def main():
    p=argparse.ArgumentParser()
    p.add_argument('input')
    a=p.parse_args()
    data=json.load(open(a.input))
    groups=defaultdict(dict)
    for row in data['rows']:groups[row['variant']][row['seed']]=row
    base=groups['baseline']
    result={'seconds':data['seconds'],'flow':data['flow'],'heavy':data['heavy'],'variants':{}}
    for name,group in groups.items():
        seeds=sorted(set(base)&set(group))
        assert all(base[s]['demand_sha256']==group[s]['demand_sha256'] for s in seeds)
        summary={'paired_seeds':len(seeds)}
        for metric in ('passed','active','queue_time_integral','hard_brake_events','jam_removed','wall_seconds'):
            values=[group[s][metric] for s in seeds]
            diffs=[group[s][metric]-base[s][metric] for s in seeds]
            rng=random.Random(0)
            boot=sorted(statistics.mean(rng.choices(diffs,k=len(diffs))) for _ in range(4000))
            summary[metric]={'mean':statistics.mean(values),'paired_mean_change':statistics.mean(diffs),
                             'paired_bootstrap_95':[boot[100],boot[3899]]}
        counts=defaultdict(int)
        for row in group.values():
            for key,value in row['gap_counts'].items():counts[key]+=value
        summary['gap_counts']=dict(counts)
        result['variants'][name]=summary
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
