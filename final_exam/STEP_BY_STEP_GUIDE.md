# Final Project — Sepang Reactive Controller Competition (Challenges 1 & 2)

Everything needed for both challenges is organized inside `final_exam/` and wired into `f1tenth_gym_ros` and `controllers`.

## What Was Configured
1. **Challenge 1 — Static Obstacle Challenge (`sim_challenge1.yaml`)**:
   - Created `Sepang_obs_map.png` and `Sepang_obs_map.yaml` with **5 static obstacles** (`~0.53 m × 0.53 m`) placed on alternating sides around the 511.17 m Sepang circuit.
   - Runs 1 robot (`ego_racecar`) at `(0.2264, 0.0221, -3.0561)` using `ego_fast_gap_node` + `lap_timer_node` (`target_laps: 10`, `minimum_lap_distance: 400.0`, `max_lap_time: 300.0`).
2. **Challenge 2 — Dynamic Obstacle / Overtaking Challenge (`sim.yaml`)**:
   - Runs 4 robots on `Sepang_map` positioned consecutively **5.0 m apart** along the pit straight, with `ego_racecar` at the rear:
     - `ego_racecar` (rear, `0 m`): `(0.2264, 0.0221, -3.0561)` — `ego_fast_gap_node`
     - `opp_racecar` (`+5 m`): `(-4.7556, -0.4008, -3.0523)` — `multi_agent_normal_driver_node`
     - `car3_racecar` (`+10 m`): `(-9.7370, -0.8316, -3.0649)` — `multi_agent_normal_driver_node`
     - `car4_racecar` (`+15 m`): `(-14.7196, -1.2471, -3.0480)` — `multi_agent_normal_driver_node`
3. **RViz Title & Dynamic Paths**:
   - RViz uses `chanchal.rviz` and `set_rviz_title.py` so the window title shows `chanchal`.
   - Scripts resolve `REPO_DIR` dynamically via `BASH_SOURCE` / `~`.

---

## Challenge 1 — Run Static Obstacle Challenge (5 Obstacles, 10 Laps + Bag)
```bash
cd ~/F1Tenth-Repository
chmod +x final_exam/*.sh
./final_exam/run_challenge1_static.sh
./final_exam/verify_bag.sh
```

## Challenge 2 — Run Dynamic Overtaking Challenge (4 Cars @ 5 m Spacing, 10 Laps + Bag)
```bash
cd ~/F1Tenth-Repository
./final_exam/run_final_exam.sh
./final_exam/verify_bag.sh
```

## Manual Launch (Optional `sim_speedup`)
```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Repository
colcon build --packages-select f1tenth_gym_ros controllers
source install/setup.bash

# Challenge 1:
ros2 launch f1tenth_gym_ros gym_bridge_launch.py challenge:=1 sim_speedup:=2.5
# Challenge 2:
ros2 launch f1tenth_gym_ros gym_bridge_launch.py challenge:=2 sim_speedup:=2.5
```
