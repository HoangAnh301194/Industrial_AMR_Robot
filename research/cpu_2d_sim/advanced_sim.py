#!/usr/bin/env python3
"""Four AMR research pipeline: adaptive slots, batch allocation, epoch barrier,
and stop/replan at a grid-slot boundary after a new stationary obstacle.
"""
import argparse
import csv
from dataclasses import replace
import itertools
import json
import math
from pathlib import Path
import time
from simulator import Grid, load_warehouse, scenario, astar, plan, position, metrics
from kinematic_sim import Config, execute
from protocol import IDS, PeerEpoch, allocate, agreement

def bids(grid,starts,targets):
    rows={}
    for i,s in enumerate(starts):
        row=[]
        for g in targets:
            p=astar(grid,s,g)
            row.append((len(p)-1)*grid.resolution if p else math.inf)
        rows[i]=tuple(row)
    return rows

def distributed_allocate(grid,starts,targets):
    rows=bids(grid,starts,targets)
    # Each peer receives all three other bid rows and solves locally.
    local=[allocate({j:rows[j] for j in IDS}) for i in IDS]
    if any(x!=local[0] for x in local):
        raise RuntimeError("assignment disagreement")
    cost,assignment=local[0]
    return [targets[j] for j in assignment],assignment,cost,12

def obstacle_event(grid,paths,goals,cut,radius=.56):
    """Find a future route cell not overlapping current disks or goals.
    Added cells represent conservatively inflated obstacle in configuration space.
    Event is observed before movement into it, not a moving-object predictor.
    """
    current=[position(p,cut) for p in paths]
    future=sorted({q for p in paths for q in p[cut+1:]})
    for center in future:
        cells={q for q in ((x,y) for x in range(grid.width) for y in range(grid.height))
               if math.dist(q,center)*grid.resolution<=radius+grid.resolution/2}
        if any(q in cells for q in current+list(goals)):
            continue
        if not grid.free(center):
            continue
        if not any(q in cells for p in paths for q in p[cut+1:]):
            continue
        return center,cells
    return None,set()

def run_episode(grid,seed,inject=True,drop=False):
    c=Config(adaptive_slots=True)
    starts,targets=scenario(grid,4,seed,c.separation)
    goals,assignment,cost,bid_messages=distributed_allocate(grid,starts,targets)
    info={}
    paths,success,planning=plan(grid,starts,goals,"adaptive_peer",details=info)
    peers=[PeerEpoch(i) for i in IDS]
    ready,messages,h=agreement(peers,0,dict(paths=paths,assignment=assignment))
    if not ready or not all(success):
        raise RuntimeError("initial plan not agreed/complete")
    initial_headings=[0,math.pi/2,math.pi,-math.pi/2]
    fixed,_=execute(grid,paths,success,goals,Config(),initial_headings)
    adaptive,_=execute(grid,paths,success,goals,c,initial_headings)
    cut=min(3,max(len(p)-1 for p in paths))
    center,cells=obstacle_event(grid,paths,goals,cut) if inject else (None,set())
    phases=[]; event=None; blocked=False; replans=0; replan_ms=0.; plan_messages=info["peer_messages"]
    if center is None:
        m,tr=execute(grid,paths,success,goals,c,initial_headings)
        phases.append(tr)
    else:
        prefix=[p[:cut+1] for p in paths]
        mid=[p[-1] for p in prefix]
        before,first=execute(grid,prefix,[True]*4,mid,c,initial_headings)
        phases.append(first)
        headings=[q[2] for q in first["samples"][-1]["poses"]]
        changed=replace(grid,blocked=grid.blocked|frozenset(cells))
        event=dict(t_s=before["makespan_s"],center=grid.xy(center),blocked=sorted(cells),slot=cut)
        details={}
        nxt,ok,elapsed=plan(changed,mid,goals,"adaptive_peer",details=details)
        replans=1;replan_ms=elapsed*1000;plan_messages+=details["peer_messages"]
        ready,count,h=agreement(peers,1,dict(paths=nxt,blocked=sorted(cells)),drop=(0,1) if drop else None)
        messages+=count
        # Fail closed: no movement on an incomplete plan or missing acknowledgement.
        if not ready or not all(ok):
            blocked=True
        else:
            after,second=execute(changed,nxt,ok,goals,c,headings)
            phases.append(second)
    samples=[];offset=0.
    for i,phase in enumerate(phases):
        for f in phase["samples"][1 if i else 0:]:
            samples.append(dict(f,t=round(f["t"]+offset,9),slot=f["slot"]+(cut if i else 0)))
        offset=samples[-1]["t"]
    final=samples[-1]["poses"]
    arrived=[math.dist(q[:2],grid.xy(g))<=1e-6 for q,g in zip(final,goals)]
    all_metrics=[p["metrics"] for p in phases]
    result=dict(seed=seed,robots=4,completed=sum(arrived),blocked=blocked,event=event is not None,
                replans=replans,assignment_cost_m=cost,bid_messages=bid_messages,
                agreement_messages=messages,reservation_messages=plan_messages,
                fixed_makespan_s=fixed["makespan_s"],adaptive_makespan_s=adaptive["makespan_s"],
                makespan_s=offset,min_separation_m=min(m["min_separation_m"] for m in all_metrics),
                conflict_pairs_upper_bound=sum(m["conflict_pairs"] for m in all_metrics),
                max_tracking_error_m=max(m["max_tracking_error_m"] for m in all_metrics),
                planning_ms=planning*1000,replan_ms=replan_ms)
    tr=dict(width=grid.width,height=grid.height,resolution=grid.resolution,origin=grid.origin,
            blocked=sorted(grid.blocked),goals=[grid.xy(g) for g in goals],
            paths=[list(itertools.chain.from_iterable(p["paths"][i] for p in phases)) for i in IDS],
            samples=samples,metrics=result,separation=c.separation,dt=c.dt,
            event=event,assignment=list(assignment),success=arrived)
    # Adapter manifest is for static original start/goal assignment only, NOT a replay of dynamic obstacles.
    manifest=dict(schema=1,frame="map",robots=[dict(name=f"amr_{i+1}",start=list(grid.xy(starts[i])),
                  goal=[*grid.xy(goals[i]),0.0]) for i in IDS],source_seed=seed,
                  mode="serial_nav2_demo",dynamic_event_included=False)
    return result,tr,manifest

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seeds",type=int,nargs="+",default=[42])
    p.add_argument("--out",type=Path,default=Path("sim2d_swarm"))
    p.add_argument("--no-obstacle",action="store_true")
    p.add_argument("--drop-ack",action="store_true")
    a=p.parse_args();g=load_warehouse();a.out.mkdir(parents=True,exist_ok=True)
    template=Path(__file__).with_name("kinematic_viewer.html").read_text()
    rows=[]
    for seed in a.seeds:
        m,tr,manifest=run_episode(g,seed,not a.no_obstacle,a.drop_ack)
        rows.append(m);raw=json.dumps(tr,allow_nan=False)
        (a.out/f"swarm_4_{seed}.json").write_text(raw)
        (a.out/f"swarm_4_{seed}.html").write_text(template.replace("__TRACE_JSON__",raw))
        (a.out/f"nav2_manifest_{seed}.json").write_text(json.dumps(manifest,indent=2))
        print(json.dumps(m,allow_nan=False),flush=True)
    with (a.out/"benchmark.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
if __name__=="__main__":
    main()
