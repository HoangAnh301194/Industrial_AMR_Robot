"""Pure Python validation for the explicitly serial Nav2 demo bridge."""
import math

def validate_manifest(data):
    if not isinstance(data,dict) or data.get("schema")!=1 or data.get("frame")!="map" or data.get("mode")!="serial_nav2_demo" or data.get("dynamic_event_included") is not False:
        raise ValueError("expected static serial Nav2 manifest v1 in map frame")
    robots=data.get("robots")
    if not isinstance(robots,list) or len(robots)!=4:
        raise ValueError("exactly four robots required")
    names=set()
    for r in robots:
        if not isinstance(r,dict) or r.get("name") not in {f"amr_{i}" for i in range(1,5)} or r["name"] in names:
            raise ValueError("invalid/duplicate robot")
        names.add(r["name"])
        for key,n in (("start",2),("goal",3)):
            v=r.get(key)
            if not isinstance(v,list) or len(v)!=n or any(type(x) not in (int,float) or not math.isfinite(x) for x in v):
                raise ValueError("invalid coordinates")
    return sorted(robots,key=lambda r:r["name"])
