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
Previous baseline: four robots, peer method. Existing independent and reservation modes are retained for comparison; --method all runs all four for four robots. Each peer maintains a local reservation cache, broadcasts its own initial position and committed path and plans on token receipt (ID order). Four peers exchange 24 directed path-message deliveries per episode (12 initial + 12 updates); the harness emulates reliable all-to-all transport and token delivery, not network traffic or timing. Paths execute concurrently. This is a cooperative decentralized-planning prototype with ideal communications, known map, known goals, and synchronized time, not an emergent swarm, dynamic distributed collision avoidance, differential-drive controller or deployed ROS 2 network. No dynamics; no heading or turn-time constraints. Older fleet sizes are still accepted for reproducibility, but CI and default usage focus on four.

## Adaptive peer negotiation (default)
Four robots only. Before any movement, try ID order, then prioritize failed peers and retry unused permutations (at most 24). Each round resets positions and reservations, so it is not an unsafe online path replacement. Stop at first full solution; otherwise select the best partial result by completed count, makespan and total planned time. Unsuccessful robots stay at start. This improves negotiation deadlocks but cannot guarantee a solution or recover a real moving robot from deadlock. Each round counts 24 directed reservation deliveries; token/round-control/consensus messages and network latency are not modeled. Selection of the round is simulated by a shared harness, not distributed consensus. JSON trace contains every attempted order and completion count. CSV records priority_rounds, peer_messages and selected_order (1-based). No change to robot count or dynamics model. 

```bash
python3 research/cpu_2d_sim/simulator.py --method adaptive_peer --seeds 42 45 46
python3 research/cpu_2d_sim/simulator.py --method all --seeds 42 43 44 45 46 47 48 49 50 51 --out sim2d_benchmark
```

## Differential-drive kinematic execution (V3)
Use the separate runner, preserving the existing grid benchmark:
```bash
python3 research/cpu_2d_sim/kinematic_sim.py
python3 research/cpu_2d_sim/kinematic_sim.py --seeds 42 43 44 45 46 47 48 49 50 51
```
Four AMRs; no ROS, Gazebo or GPU. Unicycle equations xdot=v cos(theta), ydot=v sin(theta), theta_dot=omega; exact constant-command integration, wheel radius 0.110 m and separation 0.620 m from URDF. Default v_max=0.5 m/s, omega_max=pi/2 rad/s, dt=0.05 s; these are modeling assumptions. Synchronized slots rotate in place for up to 2 s then translate 0.5 m over 1 s; stationary agents wait. This intentionally conservative retiming preserves the space-time reservation: all peers share the same translation progress, rotation keeps the disk footprint fixed. Saturated pose-error commands follow the next scheduled pose; ideal state feedback and ideal actuation (no noise, delays, acceleration, dynamics, tracking disturbances). No independent corner smoothing. At dt other than default, phase durations round up to a whole number of steps.
Output: benchmark.csv, per-seed motion CSV (x,y,theta,v,omega,wheel rates), JSON trace and offline HTML playback with headings, speed selector and motion table. Swept clearance checked during every integration step. A success flag means arrival at the planned goal within 1e-6 m; collision metrics separate. CPU execution timing excludes planning and file output. Near-zero tracking errors are numerical consistency checks, not validation of hardware robustness. Not a deployed controller; no dynamic obstacles, runtime replan or actual P2P network yet. Compare makespan only to the same retiming model.

## Tasks 07–11 research prototype
```bash
python research/cpu_2d_sim/kinematic_sim.py --adaptive-slots
python research/cpu_2d_sim/advanced_sim.py --seeds 42 43 44 45 46 47 48 49 50 51
python research/cpu_2d_sim/advanced_sim.py --seeds 43 --drop-ack --out sim2d_fault
```
Adaptive slots retain shared translation progress and rotate only as long as the largest required heading change. Advanced simulator allocates four independent destination tasks using peer bid rows (A* distance, exact permutation assignment) and an emulated unanimous epoch/digest barrier. No packet timing, real consensus or recurring task queue. A newly appearing stationary obstacle is injected at an exact slot boundary, inflated in configuration space and avoided after all four peers stop and negotiate again. No moving obstacle prediction or asynchronous mid-edge emergency braking. Failed replan or missing vote stops all peers; no new movement until a full plan and unanimous acknowledgement. Output HTML shows added blocked cells red after event. Conflict pairs across phases reported as upper bound. The fixed vs adaptive makespan comparison uses the same initial assignment and route before obstacle injection, not the dynamic episode.
Nav2 adapter: generated nav2_manifest files contain initial static assignment only, not dynamic obstacle or synchronized paths. After building ROS workspace:
```bash
ros2 run factory_delivery_amr_fleet swarm_nav2_bridge --ros-args -p manifest:=$PWD/sim2d_swarm/nav2_manifest_42.json
```
Dry run by default. Explicit execute:=true only in an isolated simulation with four separately launched namespaced Nav2 instances, shared matching map, robots at manifest start positions and no other command sources. Serial NavigateToPose only, one goal at a time. Nav2 can choose different paths; this does NOT transfer space-time guarantees, map obstacle updates or peer protocol into ROS. Existing Gazebo launch spawns at most two robots; four-robot spawn and live ROS integration need separate validation. No physical robot use until independent safety system, watchdog and cancel behavior verified. ROS runtime not verified in CPU-only CI.
