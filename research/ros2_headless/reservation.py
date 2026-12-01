"""Conservative spatial corridor reservation for four crossing AMRs.
No timed reservation claim: a corridor is held until the entire goal completes.
"""
import math
from itertools import combinations

STARTS=[(-4.75,-1.25,0.),(4.75,1.25,math.pi),(-1.25,-3.75,math.pi/2),(1.25,3.75,-math.pi/2)]
GOALS=[(4.75,-1.25,0.),(-4.75,1.25,math.pi),(-1.25,3.75,math.pi/2),(1.25,-3.75,-math.pi/2)]
MARGIN=.40
SEPARATION=1.2
IDS=tuple(range(4))

def point_segment(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    denom=dx*dx+dy*dy
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/denom)) if denom else 0.
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)

def segment_distance(a,b,c,d):
    def cross(p,q,r):return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    if (cross(a,b,c)*cross(a,b,d)<0 and cross(c,d,a)*cross(c,d,b)<0):
        return 0.
    return min(point_segment(a,c,d),point_segment(b,c,d),point_segment(c,a,b),point_segment(d,a,b))

def corridor_distance(i,j):
    return segment_distance(STARTS[i],GOALS[i],STARTS[j],GOALS[j])

def compatible(i,j):
    return corridor_distance(i,j)>=SEPARATION+2*MARGIN-1e-9

def inside(i,p):
    return point_segment(p,STARTS[i],GOALS[i])<=MARGIN+1e-9

def grant_valid(ids,poses):
    if len(poses)!=4 or any(i not in IDS for i in ids) or len(ids)!=len(set(ids)):
        return False
    return (all(compatible(i,j) for i,j in combinations(ids,2)) and
            all(point_segment(poses[j],STARTS[i],GOALS[i])>=SEPARATION+MARGIN-1e-9
                for i in ids for j in IDS if j not in ids))

def choose(waiting,poses):
    """Maximum compatible batch; deterministic robot ID tie break."""
    waiting=sorted(set(waiting))
    for n in range(len(waiting),0,-1):
        for subset in combinations(waiting,n):
            if grant_valid(subset,poses):return list(subset)
    return []
