# CPU-only 2D simulator — four AMR focus
Python 3.10+ standard library only. No ROS 2, Gazebo, GPU, pip installation or display required. Run from repository root:

```bash
python3 research/cpu_2d_sim/simulator.py
python3 research/cpu_2d_sim/simulator.py --robots 4 --method all --seeds 42 43 44 45 46 47 48 49 50 51 --out sim2d_benchmark
python3 -m unittest discover -s research/cpu_2d_sim -p 'test_*.py' -v
```

Windows: replace python3 with python or py -3. Open generated HTML files directly in a browser (offline playback, Play/Pause/step slider); CSV is the benchmark; JSON contains all paths. All methods receive identical start/goal sets per seed. Unsatisfiable endpoint packing is explicitly skipped and logged in rejected.json, not counted as success.

## Model
- Warehouse Lite P2 map, 16 x 10 m, 0.5 m planning grid, four-neighbor motion + wait. Static inflation includes circumscribed robot radius 0.56 m, half step and pixel uncertainty. Conservative; narrow corridors may become unavailable. Robot radius approximates 0.86 x 0.70 m footprint; 1.2 m center separation. Fixed 0.5 m/s, 1 second per tick. No acceleration, orientation, wheel slip, LiDAR, AMCL or Nav2 physics.
- Independent A* baseline ignores other robots. Prioritized space-time A* reserves paths, checks continuous swept disk separation including edge swaps, waits and holds goal occupancy indefinitely. Unplanned/failed robots stay at start. Deterministic longest-first planning priority; finite horizon 120 steps and 30,000 expansions per robot. Not complete/optimal MAPF; failure does not prove no solution. No dynamic task arrivals, pickup/lift, battery or fully autonomous swarm.
- Completed means a path was found to goal, not collision-free completion for independent A*. Conflicts count separation violations (not physical collisions); pair-steps count robot pairs violating at any instant in a time interval. Makespan and throughput are for the planned episode, partial runs may look deceptively fast; compare completion rate and violations first. Planning time excludes map and scenario generation and varies by hardware. No rendering cost included. All distances are meters. Wall violations use inflated grid, not a physics engine.
- This standalone research prototype does not replace the deployed ROS fleet manager; successful paths must be validated in Gazebo or real-world tests. HTML rings show only integer-time proximity; swept conflicts between ticks are captured in CSV.

## Four-robot peer coordination baseline
Default: four robots, peer method. Existing independent and reservation modes are retained for comparison; --method all runs all three. Each peer maintains a local reservation cache, broadcasts its own initial position and committed path and plans on token receipt (ID order). Four peers exchange 24 directed path-message deliveries per episode (12 initial + 12 updates); the harness emulates reliable all-to-all transport and token delivery, not network traffic or timing. Paths execute concurrently. This is a cooperative decentralized-planning prototype with ideal communications, known map, known goals, and synchronized time, not an emergent swarm, dynamic distributed collision avoidance, differential-drive controller or deployed ROS 2 network. No dynamics; no heading or turn-time constraints. Older fleet sizes are still accepted for reproducibility, but CI and default usage focus on four.
