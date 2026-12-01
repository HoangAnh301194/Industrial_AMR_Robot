#!/usr/bin/env python3
"""Deterministic, dependency-free multi-AMR grid simulator. Python >= 3.10."""
import argparse
import csv
from dataclasses import dataclass
import heapq
import itertools
import json
import math
from pathlib import Path
import random
import time
from peer import peer_plan, adaptive_peer_plan

DEFAULT_MAP = Path(__file__).resolve().parents[2] / "src/factory_delivery_amr_navigation/maps/warehouse_lite.pgm"

@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    blocked: frozenset
    resolution: float = 0.5
    origin: tuple = (-8., -5.)

    def free(self, p):
        return 0 <= p[0] < self.width and 0 <= p[1] < self.height and p not in self.blocked

    def neighbors(self, p, wait=False):
        for dx, dy in ((1,0),(-1,0),(0,1),(0,-1), *((((0,0),) if wait else ()))):
            q = p[0]+dx, p[1]+dy
            if self.free(q):
                yield q

    def xy(self, p):
        return tuple(self.origin[i]+(p[i]+0.5)*self.resolution for i in (0,1))

def load_warehouse(path=DEFAULT_MAP, cell=0.5, radius=0.56):
    """P2 map: 0.1 m pixels, origin (-8,-5); conservative disk inflation."""
    tokens = []
    for line in Path(path).read_text().splitlines():
        tokens.extend(line.split("#",1)[0].split())
    if tokens[0] != "P2":
        raise ValueError("Only ASCII PGM P2 is supported")
    w,h,maximum = map(int,tokens[1:4])
    vals = list(map(int,tokens[4:]))
    if w != 160 or h != 100 or maximum != 255 or len(vals) != w*h:
        raise ValueError("Expected Warehouse Lite PGM 160x100, maxval 255")
    if not math.isfinite(cell) or not math.isfinite(radius) or cell <= 0 or radius < 0:
        raise ValueError("invalid cell or radius")
    scale = round(cell / .1)
    if scale < 1 or abs(scale*.1-cell)>1e-8 or w%scale or h%scale:
        raise ValueError("cell must be an integer multiple of 0.1 m dividing both dimensions")
    # Unknown pixels are occupied. Flip image rows into Cartesian grid.
    occupied = [(c+.5,h-r-.5) for r in range(h) for c in range(w) if vals[r*w+c]<250]
    cutoff = (radius+cell/2+math.sqrt(2)*.05)/.1
    blocked = set()
    for y in range(h//scale):
        for x in range(w//scale):
            px,py=(x+.5)*scale,(y+.5)*scale
            if any((px-a)**2+(py-b)**2 <= cutoff**2 for a,b in occupied):
                blocked.add((x,y))
    return Grid(w//scale,h//scale,frozenset(blocked),cell)

def manhattan(a,b):
    return abs(a[0]-b[0])+abs(a[1]-b[1])

def position(path,t):
    return path[min(t,len(path)-1)]

def swept_distance2(a,b,c,d):
    """Squared minimum center separation during simultaneous linear moves a->b,c->d."""
    rx,ry = a[0]-c[0],a[1]-c[1]
    vx,vy = b[0]-a[0]-d[0]+c[0],b[1]-a[1]-d[1]+c[1]
    vv=vx*vx+vy*vy
    tau=max(0.,min(1.,-(rx*vx+ry*vy)/vv)) if vv else 0.
    return (rx+tau*vx)**2+(ry+tau*vy)**2

def astar(grid,start,goal):
    if not grid.free(start) or not grid.free(goal):
        return None
    heap=[(manhattan(start,goal),0,start)]
    cost={start:0}; parent={}
    while heap:
        _,g,p=heapq.heappop(heap)
        if g!=cost[p]:
            continue
        if p==goal:
            path=[p]
            while p in parent:
                p=parent[p]; path.append(p)
            return path[::-1]
        for q in grid.neighbors(p):
            if g+1<cost.get(q,math.inf):
                cost[q]=g+1; parent[q]=p
                heapq.heappush(heap,(g+1+manhattan(q,goal),g+1,q))
    return None

def space_time_astar(grid,start,goal,others,separation=1.2,horizon=120,max_expansions=30000):
    """Prioritized MAPF; waits permitted; terminal cells occupied indefinitely.
    Checks swept disk clearance for every edge, including swaps and crossing.
    Returns None when the finite search budget cannot find a feasible path.
    """
    if not grid.free(start) or not grid.free(goal):
        return None
    limit2=(separation/grid.resolution)**2
    if any(swept_distance2(start,start,p[0],p[0])<limit2-1e-9 for p in others):
        return None
    if any(swept_distance2(goal,goal,p[-1],p[-1])<limit2-1e-9 for p in others):
        return None
    # Goal can be held only after the final conflicting segment of every other path.
    hold_from=0
    for p in others:
        for t in range(len(p)-1):
            if swept_distance2(goal,goal,p[t],p[t+1])<limit2-1e-9:
                hold_from=max(hold_from,t+1)
    # Reservations indexed by simulation time, compressed after paths finish.
    last=max((len(p)-1 for p in others),default=0)
    segments=[[(position(p,t),position(p,t+1)) for p in others] for t in range(last+1)]
    def allowed(a,b,t):
        return all(swept_distance2(a,b,c,d)>=limit2-1e-9 for c,d in segments[min(t,last)])
    start_state=(start,0)
    heap=[(manhattan(start,goal),0,start)]
    parent={}; seen={start_state}; expanded=0
    while heap and expanded<max_expansions:
        _,t,p=heapq.heappop(heap)
        expanded+=1
        if p==goal and t>=hold_from:
            path=[p]; state=(p,t)
            while state in parent:
                state=parent[state]; path.append(state[0])
            return path[::-1]
        if t>=horizon:
            continue
        for q in grid.neighbors(p,wait=True):
            state=(q,t+1)
            if state in seen or not allowed(p,q,t):
                continue
            seen.add(state); parent[state]=(p,t)
            heapq.heappush(heap,(t+1+manhattan(q,goal),t+1,q))
    return None

def scenario(grid,n,seed,separation=1.2):
    """Reproducible separated start/goal pairs in the largest connected component."""
    if n<1:
        raise ValueError("robots must be positive")
    free={(x,y) for x in range(grid.width) for y in range(grid.height) if grid.free((x,y))}
    components=[]
    while free:
        p=min(free); free.remove(p); component=[p]
        for q in component:
            for r in grid.neighbors(q):
                if r in free:
                    free.remove(r); component.append(r)
        components.append(component)
    candidates=sorted(max(components,key=len)) if components else []
    rng=random.Random(seed)
    # All 2N endpoints separated; unplanned robots and parked robots are obstacles.
    for _ in range(50):
        rng.shuffle(candidates)
        chosen=[]
        for p in candidates:
            if all(math.dist(p,q)*grid.resolution>=separation-1e-9 for q in chosen):
                chosen.append(p)
                if len(chosen)==2*n:
                    return chosen[:n],chosen[n:]
    raise ValueError(f"cannot place {n} robots and goals at {separation} m clearance; use a larger map or fewer robots")

def plan(grid,starts,goals,method,separation=1.2,horizon=120,details=None):
    if method not in ("independent","reservation","peer","adaptive_peer"):
        raise ValueError("unknown method")
    if len(starts)!=len(goals) or not starts:
        raise ValueError("invalid endpoints")
    if method in ("peer","adaptive_peer"):
        t0=time.perf_counter()
        if method=="adaptive_peer":
            paths,success,info=adaptive_peer_plan(grid,starts,goals,space_time_astar,separation,horizon)
        else:
            paths,success,count=peer_plan(grid,starts,goals,space_time_astar,separation,horizon)
            info=dict(priority_rounds=1,peer_messages=count,selected_order=list(range(len(starts))),negotiation=[])
        if details is not None:
            details.update(info)
        return paths,success,time.perf_counter()-t0
    paths=[[p] for p in starts]; success=[False]*len(starts)
    # Longest estimated trips first, deterministic tie-breaking.
    order=sorted(range(len(starts)),key=lambda i:(-manhattan(starts[i],goals[i]),i))
    t0=time.perf_counter()
    for i in order:
        if method=="independent":
            p=astar(grid,starts[i],goals[i])
        else:
            p=space_time_astar(grid,starts[i],goals[i],[path for j,path in enumerate(paths) if j!=i],
                               separation,horizon)
        if p is not None:
            paths[i]=p; success[i]=True
    elapsed=time.perf_counter()-t0
    return paths,success,elapsed

def metrics(grid,paths,success,elapsed,separation=1.2,speed=0.5):
    """Simulation clock: one step = cell/speed; no acceleration or yaw dynamics."""
    steps=max(len(p)-1 for p in paths)
    distances=[sum(math.dist(a,b)*grid.resolution for a,b in zip(p,p[1:])) for p in paths]
    waits=sum(sum(a==b for a,b in zip(p,p[1:])) for p in paths)
    pairs=set(); conflict_steps=0; minimum=math.inf; wall_violations=0
    for p in paths:
        wall_violations+=sum(not grid.free(q) for q in p)
        wall_violations+=sum(manhattan(a,b)>1 for a,b in zip(p,p[1:]))
    for i,j in itertools.combinations(range(len(paths)),2):
        for t in range(max(1,steps)):
            a,b=position(paths[i],t),position(paths[i],t+1)
            c,d=position(paths[j],t),position(paths[j],t+1)
            distance=math.sqrt(swept_distance2(a,b,c,d))*grid.resolution
            minimum=min(minimum,distance)
            if distance<separation-1e-9:
                pairs.add((i,j)); conflict_steps+=1
    duration=steps*grid.resolution/speed
    done=sum(success)
    return dict(completed=done,failed=len(paths)-done,completion_rate=done/len(paths),
                makespan_s=round(duration,3),distance_m=round(sum(distances),3),
                wait_steps=waits,conflict_pairs=len(pairs),conflict_pair_steps=conflict_steps,
                min_separation_m=round(minimum,3) if math.isfinite(minimum) else None,
                wall_violations=wall_violations,planning_ms=round(elapsed*1000,3),
                throughput_per_min=round(done*60/duration,3) if duration else None)

def run(grid,n,seed,method,separation=1.2,horizon=120):
    starts,goals=scenario(grid,n,seed,separation)
    info={}
    paths,success,elapsed=plan(grid,starts,goals,method,separation,horizon,details=info)
    result=metrics(grid,paths,success,elapsed,separation)
    result.update(robots=n,seed=seed,method=method,peer_messages=info.get("peer_messages",0),
                  priority_rounds=info.get("priority_rounds",0),
                  selected_order="-".join(str(i+1) for i in info.get("selected_order",[])))
    return result,dict(width=grid.width,height=grid.height,resolution=grid.resolution,
                       origin=grid.origin,blocked=sorted(grid.blocked),starts=starts,goals=goals,
                       paths=paths,success=success,metrics=result,separation=separation,
                       negotiation=info.get("negotiation",[]))

def write_csv(path,rows):
    with Path(path).open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robots",type=int,default=4)
    parser.add_argument("--counts",type=int,nargs="+",help="benchmark multiple fleet sizes")
    parser.add_argument("--seeds",type=int,nargs="+",default=[42])
    parser.add_argument("--method",choices=["independent","reservation","peer","adaptive_peer","both","all"],default="adaptive_peer")
    parser.add_argument("--horizon",type=int,default=120)
    parser.add_argument("--out",type=Path,default=Path("sim2d_results"))
    a=parser.parse_args()
    if a.horizon<1:
        parser.error("horizon must be positive")
    grid=load_warehouse()
    a.out.mkdir(parents=True,exist_ok=True)
    methods=(["independent","reservation","peer","adaptive_peer"] if all(n==4 for n in (a.counts or [a.robots])) else ["independent","reservation","peer"]) if a.method=="all" else (["independent","reservation"] if a.method=="both" else [a.method])
    if "adaptive_peer" in methods and any(n!=4 for n in (a.counts or [a.robots])):
        parser.error("adaptive_peer requires exactly four robots")
    rows=[]; rejected=[]
    template=(Path(__file__).parent/"viewer.html").read_text()
    for n,seed in itertools.product(a.counts or [a.robots],a.seeds):
        try:
            scenario(grid,n,seed)
        except ValueError as exc:
            rejected.append(dict(robots=n,seed=seed,error=str(exc)))
            print("SKIP:",exc); continue
        for method in methods:
            result,trace=run(grid,n,seed,method,horizon=a.horizon)
            rows.append(result)
            stem=f"{method}_{n}_{seed}"
            raw=json.dumps(trace,allow_nan=False)
            (a.out/(stem+".json")).write_text(raw)
            (a.out/(stem+".html")).write_text(template.replace("__TRACE_JSON__",raw))
            print(json.dumps(result,allow_nan=False),flush=True)
    (a.out/"rejected.json").write_text(json.dumps(rejected,indent=2))
    if not rows:
        parser.exit(2,"No valid scenarios\n")
    write_csv(a.out/"benchmark.csv",rows)
    print(f"Saved {len(rows)} runs to {a.out}")

if __name__=="__main__":
    main()
