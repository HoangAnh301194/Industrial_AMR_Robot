#!/usr/bin/env python3
"""Synchronized differential-drive kinematic execution, CPU only."""
import argparse
import csv
from dataclasses import dataclass
import itertools
import json
import math
from pathlib import Path
import time
from simulator import load_warehouse, scenario, plan, position, swept_distance2, manhattan

@dataclass(frozen=True)
class Config:
    dt: float = 0.05
    v_max: float = 0.5
    omega_max: float = math.pi/2
    wheel_radius: float = 0.110
    wheel_separation: float = 0.620
    separation: float = 1.2
    adaptive_slots: bool = False

def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))

def clamp(v,limit):
    return max(-limit,min(limit,v))

def wheels(v,w,c):
    return ((v-c.wheel_separation*w/2)/c.wheel_radius,
            (v+c.wheel_separation*w/2)/c.wheel_radius)

def integrate(q,v,w,dt):
    """Exact zero-order-hold unicycle update for constant v, omega."""
    x,y,theta=q
    if abs(w)<1e-12:
        return x+v*dt*math.cos(theta),y+v*dt*math.sin(theta),theta
    next_theta=theta+w*dt
    return (x+v/w*(math.sin(next_theta)-math.sin(theta)),
            y+v/w*(math.cos(theta)-math.cos(next_theta)),wrap(next_theta))

def execute(grid, paths, success, goals, c=Config(), initial_headings=None):
    """Rotate all peers, then translate all peers on a shared slot clock.

    With disk footprint, rotation does not change clearance. During translation
    all centers interpolate their reserved edge at equal normalized progress.
    No independent corner retiming, no lateral motion, no dynamics or noise.
    Feedback is saturated discrete pose-error correction for an ideal plant.
    """
    n=len(paths)
    if not n or len(success)!=n or len(goals)!=n or any(not p for p in paths):
        raise ValueError("invalid paths")
    if any(not math.isfinite(x) or x<=0 for x in (c.dt,c.v_max,c.omega_max,c.wheel_radius,c.wheel_separation,c.separation)):
        raise ValueError("invalid configuration")
    for p in paths:
        if any(not grid.free(q) for q in p) or any(manhattan(a,b)>1 for a,b in zip(p,p[1:])):
            raise ValueError("path violates grid")
    if any(ok and p[-1]!=g for p,ok,g in zip(paths,success,goals)):
        raise ValueError("successful path must end at goal")
    initial_headings=[0.]*n if initial_headings is None else initial_headings
    if len(initial_headings)!=n or any(not math.isfinite(v) for v in initial_headings):
        raise ValueError("invalid initial headings")
    poses=[(*grid.xy(p[0]),wrap(h)) for p,h in zip(paths,initial_headings)]
    rotate_steps=math.ceil(math.pi/(c.omega_max*c.dt)-1e-12)
    move_steps=math.ceil(grid.resolution/(c.v_max*c.dt)-1e-12)
    slot_steps=rotate_steps+move_steps
    slots=max(len(p)-1 for p in paths)
    slot_durations=[]
    samples=[dict(t=0.,phase="initial",slot=0,poses=[list(q) for q in poses],
                  commands=[[0.,0.,0.,0.] for _ in poses])]
    arrivals=[0. if ok and len(p)==1 else None for p,ok in zip(paths,success)]
    pairs=set(); conflict_intervals=0; minimum=math.inf
    max_v=max_w=max_wheel=max_tracking=0.
    distance=[0.]*n; rotation=[0.]*n
    t0=time.perf_counter()
    def check(previous,current):
        nonlocal minimum, conflict_intervals
        for i,j in itertools.combinations(range(n),2):
            d=math.sqrt(swept_distance2(previous[i][:2],current[i][:2],previous[j][:2],current[j][:2]))
            minimum=min(minimum,d)
            if d<c.separation-1e-9:
                pairs.add((i,j)); conflict_intervals+=1
    check(poses,poses)
    for slot in range(slots):
        starts=[grid.xy(position(p,slot)) for p in paths]
        ends=[grid.xy(position(p,slot+1)) for p in paths]
        moving=[a!=b for a,b in zip(starts,ends)]
        heading=[math.atan2(b[1]-a[1],b[0]-a[0]) if m else q[2]
                 for a,b,m,q in zip(starts,ends,moving,poses)]
        actual_rotate=rotate_steps
        if c.adaptive_slots:
            angle=max(abs(wrap(h-q[2])) for h,q in zip(heading,poses))
            actual_rotate=max(0,math.ceil(angle/(c.omega_max*c.dt)-1e-12))
        slot_durations.append((actual_rotate+move_steps)*c.dt)
        for phase,steps in (("rotate",actual_rotate),("translate",move_steps)):
            for k in range(steps):
                old=poses[:]; commands=[]
                for i,q in enumerate(old):
                    if phase=="rotate":
                        v=0.; w=clamp(wrap(heading[i]-q[2])/c.dt,c.omega_max)
                        ref=starts[i]
                    else:
                        alpha=(k+1)/move_steps
                        ref=tuple(a+alpha*(b-a) for a,b in zip(starts[i],ends[i]))
                        # Along-track feedback to the next synchronized reference.
                        error=(ref[0]-q[0])*math.cos(q[2])+(ref[1]-q[1])*math.sin(q[2])
                        v=clamp(error/c.dt,c.v_max) if moving[i] else 0.
                        w=0.
                        if moving[i] and abs(wrap(heading[i]-q[2]))>1e-8:
                            raise RuntimeError("heading not aligned before translation")
                    poses[i]=integrate(q,v,w,c.dt)
                    wl,wr=wheels(v,w,c)
                    commands.append([v,w,wl,wr])
                    max_v=max(max_v,abs(v)); max_w=max(max_w,abs(w))
                    max_wheel=max(max_wheel,abs(wl),abs(wr))
                    distance[i]+=abs(v)*c.dt; rotation[i]+=abs(w)*c.dt
                    max_tracking=max(max_tracking,math.dist(poses[i][:2],ref))
                check(old,poses)
                samples.append(dict(t=round(len(samples)*c.dt,9),phase=phase,slot=slot+1,
                                    poses=[list(q) for q in poses],commands=commands))
        for i,(p,ok) in enumerate(zip(paths,success)):
            if ok and arrivals[i] is None and slot+1==len(p)-1:
                arrivals[i]=samples[-1]["t"]
    errors=[math.dist(q[:2],grid.xy(g)) for q,g in zip(poses,goals)]
    arrived=[ok and e<=1e-6 for ok,e in zip(success,errors)]
    max_arrival_error=max((e for e,ok in zip(errors,success) if ok),default=None)
    result=dict(completed=sum(arrived),planned=sum(success),makespan_s=samples[-1]["t"],
                slot_s=slot_steps*c.dt,rotate_s=rotate_steps*c.dt,translate_s=move_steps*c.dt,
                adaptive_slots=c.adaptive_slots,actual_rotate_s=sum(slot_durations)-slots*move_steps*c.dt,
                mean_slot_s=sum(slot_durations)/slots if slots else 0.,
                min_separation_m=round(minimum,6) if math.isfinite(minimum) else None,
                conflict_pairs=len(pairs),conflict_intervals=conflict_intervals,
                max_tracking_error_m=max_tracking,max_arrival_error_m=max_arrival_error,
                max_v_mps=max_v,max_omega_radps=max_w,max_wheel_radps=max_wheel,
                distance_m=sum(distance),rotation_rad=sum(rotation),
                execution_cpu_ms=(time.perf_counter()-t0)*1000)
    trace=dict(width=grid.width,height=grid.height,resolution=grid.resolution,origin=grid.origin,
               blocked=sorted(grid.blocked),goals=[grid.xy(g) for g in goals],
               paths=[[grid.xy(q) for q in p] for p in paths],samples=samples,metrics=result,
               separation=c.separation,dt=c.dt,arrivals_s=arrivals,arrival_errors_m=errors,
               success=arrived,slot_durations_s=slot_durations)
    return result,trace

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds",type=int,nargs="+",default=[42])
    parser.add_argument("--method",choices=["adaptive_peer","peer","reservation","independent"],default="adaptive_peer")
    parser.add_argument("--out",type=Path,default=Path("sim2d_kinematic"))
    parser.add_argument("--dt",type=float,default=.05)
    parser.add_argument("--v-max",type=float,default=.5)
    parser.add_argument("--omega-max",type=float,default=math.pi/2)
    parser.add_argument("--adaptive-slots",action="store_true")
    a=parser.parse_args()
    c=Config(dt=a.dt,v_max=a.v_max,omega_max=a.omega_max,adaptive_slots=a.adaptive_slots)
    grid=load_warehouse(); a.out.mkdir(parents=True,exist_ok=True)
    template=Path(__file__).with_name("kinematic_viewer.html").read_text()
    rows=[]
    for seed in a.seeds:
        starts,goals=scenario(grid,4,seed,c.separation)
        info={}
        paths,success,elapsed=plan(grid,starts,goals,a.method,c.separation,details=info)
        m,trace=execute(grid,paths,success,goals,c,initial_headings=[0,math.pi/2,math.pi,-math.pi/2])
        m.update(seed=seed,method=a.method,planning_ms=elapsed*1000,priority_rounds=info.get("priority_rounds",0))
        trace["negotiation"]=info.get("negotiation",[])
        rows.append(m)
        stem=f"{a.method}_4_{seed}"
        raw=json.dumps(trace,allow_nan=False)
        (a.out/(stem+".json")).write_text(raw)
        (a.out/(stem+".html")).write_text(template.replace("__TRACE_JSON__",raw))
        with (a.out/(stem+"_motion.csv")).open("w",newline="") as f:
            writer=csv.writer(f); writer.writerow(["t_s","slot","phase","robot","x_m","y_m","theta_rad","v_mps","omega_radps","wheel_left_radps","wheel_right_radps"])
            for sample in trace["samples"]:
                for i,(q,u) in enumerate(zip(sample["poses"],sample["commands"])):
                    writer.writerow([sample["t"],sample["slot"],sample["phase"],i+1,*q,*u])
        print(json.dumps(m,allow_nan=False),flush=True)
    with (a.out/"benchmark.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)

if __name__=="__main__":
    main()
