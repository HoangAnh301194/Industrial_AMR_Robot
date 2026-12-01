# CPU-only 2D multi-AMR simulator
Python 3.10+ standard library only. No ROS 2, Gazebo, GPU, pip installation or display required. Run from repository root:

```bash
python3 research/cpu_2d_sim/simulator.py --robots 2 --seeds 42 --out sim2d_results
python3 research/cpu_2d_sim/simulator.py --counts 2 5 10 20 --seeds 42 43 44 --out sim2d_benchmark
python3 -m unittest discover -s research/cpu_2d_sim -p 'test_*.py' -v
```

Windows: replace python3 with python or py -3. Open generated HTML files directly in a browser (offline playback, Play/Pause/step slider); CSV is the benchmark; JSON contains all paths. Both methods receive identical start/goal sets per seed. Unsatisfiable endpoint packing is explicitly skipped and logged in rejected.json, not counted as success.

## Model
- Warehouse Lite P2 map, 16 x 10 m, 0.5 m planning grid, four-neighbor motion + wait. Static inflation includes circumscribed robot radius 0.56 m, half step and pixel uncertainty. Conservative; narrow corridors may become unavailable. Robot radius approximates 0.86 x 0.70 m footprint; 1.2 m center separation. Fixed 0.5 m/s, 1 second per tick. No acceleration, orientation, wheel slip, LiDAR, AMCL or Nav2 physics.
- Independent A* baseline ignores other robots. Prioritized space-time A* reserves paths, checks continuous swept disk separation including edge swaps, waits and holds goal occupancy indefinitely. Unplanned/failed robots stay at start. Deterministic longest-first planning priority; finite horizon 120 steps and 30,000 expansions per robot. Not complete/optimal MAPF; failure does not prove no solution. No dynamic task arrivals, pickup/lift, battery or distributed swarm.
- Completed means a path was found to goal, not collision-free completion for independent A*. Conflicts count separation violations (not physical collisions); pair-steps count robot pairs violating at any instant in a time interval. Makespan and throughput are for the planned episode, partial runs may look deceptively fast; compare completion rate and violations first. Planning time excludes map and scenario generation and varies by hardware. No rendering cost included. All distances are meters. Wall violations use inflated grid, not a physics engine.
- This standalone research prototype does not replace the deployed ROS fleet manager; successful paths must be validated in Gazebo or real-world tests. HTML rings show only integer-time proximity; swept conflicts between ticks are captured in CSV.
