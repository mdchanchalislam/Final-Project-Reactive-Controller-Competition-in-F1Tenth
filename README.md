# F1Tenth Final Project — Sepang Track (Chanchal)

**Author:** Md Chanchal Islam (Chanchal)  
**Repository:** [mdchanchalislam/Final-Project-Reactive-Controller-Competition-in-F1Tenth](https://github.com/mdchanchalislam/Final-Project-Reactive-Controller-Competition-in-F1Tenth)  
**Demo Video (YouTube):** [Watch on YouTube](https://youtu.be/F5XL3MjjlE4?si=yQ6_G5xj0G-DEkqa)

## Project overview
This project uses a **Follow-the-Gap (FTG) + Disparity Extender** reactive obstacle-avoidance controller (`ego_fast_gap_node.py`) for an F1Tenth vehicle in the ROS 2 / F1Tenth Gym simulator on the **Sepang** circuit. The controller reads LiDAR data and odometry, extends obstacle disparities, masks a safety bubble around the nearest obstacle, and publishes high-speed Ackermann steering and speed commands.

Both competition challenges are implemented and verified:
- **Challenge 1 (Static Obstacle Challenge):** 1 vehicle (`ego_racecar`) navigating `Sepang_obs_map` with 5 static obstacles (`~0.53 m × 0.53 m`) placed on alternating sides of the track.
- **Challenge 2 (Dynamic Obstacle / Overtaking Challenge):** 4 vehicles on `Sepang_map` spaced **5.0 m** apart (`ego_racecar` at the rear `0 m`, followed by `opp_racecar` at `+5 m`, `car3_racecar` at `+10 m`, and `car4_racecar` at `+15 m`), where `ego_racecar` overtakes the 3 Pure Pursuit opponents over 10 clean laps.

## Track Map (Sepang)

<p align="center">
  <img src="src/f1tenth_gym_ros/maps/Sepang_map.png" width="400" alt="Sepang Map" />
  <img src="src/f1tenth_gym_ros/maps/Sepang_obs_map.png" width="400" alt="Sepang Obstacle Map" />
  <br />
  <em>Left: Sepang_map.png (Challenge 2) &nbsp;|&nbsp; Right: Sepang_obs_map.png with 5 static obstacles (Challenge 1)</em>
</p>

Map YAML configuration (`src/f1tenth_gym_ros/maps/Sepang_map.yaml`):
```yaml
image: Sepang_map.png
resolution: 0.05944
origin: [-66.15462837870969,-58.7392475352799, 0.000000]
negate: 0
occupied_thresh: 0.45
free_thresh: 0.196
```

## Challenge results

### Challenge 1 — Static Obstacle Challenge (`Sepang_obs_map`)
The recorded run completed 10 consecutive clean laps around Sepang with 5 static obstacles.

| Metric | Result |
|---|---:|
| Completed laps | 10 / 10 |
| Fastest lap | 112.02 s |
| Average lap | 113.28 s |
| Slowest lap | 114.82 s |

See [`final_exam/lap_results_challenge1.txt`](final_exam/lap_results_challenge1.txt) for individual lap times:
`112.53, 113.11, 112.21, 113.43, 112.84, 112.02, 112.90, 114.79, 114.82, 114.15` (s)

### Challenge 2 — Dynamic Obstacle / Overtaking Challenge (`Sepang_map`, 4 cars)
The recorded run completed 10 consecutive clean laps while overtaking 3 Pure Pursuit opponent vehicles spaced 5.0 m apart.

| Metric | Result |
|---|---:|
| Completed laps | 10 / 10 |
| Fastest lap | 111.07 s |
| Average lap | 114.92 s |
| Slowest lap | 124.10 s |

See [`final_exam/lap_results_4cars.txt`](final_exam/lap_results_4cars.txt) for individual lap times:
`116.53, 111.07, 111.74, 124.10, 112.07, 112.23, 116.96, 120.21, 112.69, 111.60` (s)

## Environment
- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- Workspace: `~/F1Tenth-Repository`
- Track maps: `Sepang_map` (`Sepang_map.yaml`) & `Sepang_obs_map` (`Sepang_obs_map.yaml`)
- RViz profile: `src/f1tenth_gym_ros/launch/chanchal.rviz` (window title: `chanchal`)

## ROS topics
- **Primary (`ego_racecar`, rear `0 m`):**
  - LiDAR input: `/scan`
  - Drive output: `/drive`
  - Odometry: `/ego_racecar/odom`
  - Collision: `/ego_racecar/collision` (and aggregate `/ego_collision`)
- **Secondary 1 (`opp_racecar`, `+5 m`):** `/opp_scan`, `/opp_drive`, `/opp_racecar/odom`, `/opp_racecar/collision`
- **Secondary 2 (`car3_racecar`, `+10 m`):** `/car3_scan`, `/car3_drive`, `/car3_racecar/odom`, `/car3_racecar/collision`
- **Secondary 3 (`car4_racecar`, `+15 m`):** `/car4_scan`, `/car4_drive`, `/car4_racecar/odom`, `/car4_racecar/collision`

## Build
```bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
colcon build --packages-select f1tenth_gym_ros controllers
source install/setup.bash
```

## Run

### Option 1: Automated Competition Scripts (Sim + Controllers + Lap Timer + Bag Recording)
```bash
cd ~/F1Tenth-Repository
chmod +x final_exam/*.sh

# Challenge 1 (5 static obstacles, 1 car, 10 clean laps + rosbag2):
./final_exam/run_challenge1_static.sh

# Challenge 2 (4 cars spaced 5 m apart, ego at rear, 10 clean laps + rosbag2):
./final_exam/run_final_exam.sh

# Verify recorded bag:
./final_exam/verify_bag.sh
```

### Option 2: Manual Launch
Start the simulator in Terminal 1:
```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash

# Challenge 1:
ros2 launch f1tenth_gym_ros gym_bridge_launch.py challenge:=1

# Challenge 2:
ros2 launch f1tenth_gym_ros gym_bridge_launch.py challenge:=2
```

Run the ego controller in Terminal 2:
```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
python3 ~/F1Tenth-Repository/final_exam/ego_fast_gap_node.py
```

Run the lap timer in Terminal 3:
```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
python3 ~/F1Tenth-Repository/final_exam/lap_timer_node.py
```

## Follow-the-Gap + Disparity Extender method
1. Read the LiDAR `/scan` and `/ego_racecar/odom` speed feedback.
2. Clean invalid (`NaN`, `Inf`) and out-of-range readings (clipped to `max_range: 18.0 m`).
3. Restrict the scan to the forward field of view (`fov_angle: 1.65 rad`).
4. Apply the **Disparity Extender** (`disparity_threshold: 0.35 m`) to pad obstacle edges by the vehicle half-width (`car_half_width: 0.36 m`).
5. Identify the closest obstacle and mask a safety bubble (`bubble_radius: 0.50 m`) around it.
6. Find the largest remaining free-space gap.
7. Select the target point inside that gap and convert the target angle to steering (`steer_smoothing: 0.40`).
8. Compute speed (`min_speed: 1.5 m/s` to `max_speed: 10.0 m/s`) using lateral grip limiting (`a_lat_safe: 5.8 m/s^2`) and obstacle distance.
9. Publish an `AckermannDriveStamped` command to `/drive`.

## Files included in the repository
- `final_exam/ego_fast_gap_node.py` — Reactive Follow-the-Gap + Disparity Extender ego controller
- `final_exam/lap_timer_node.py` — 10-lap timer and collision monitor
- `final_exam/opp_normal_driver_node.py` — Pure Pursuit secondary driver
- `src/controllers/controllers/multi_agent_normal_driver_node.py` — Multi-agent Pure Pursuit driver (`opp_racecar`, `car3_racecar`, `car4_racecar`)
- `final_exam/Sepang_centerline.csv` — Sepang circuit centerline waypoints
- `final_exam/run_challenge1_static.sh`, `final_exam/run_final_exam.sh`, `final_exam/verify_bag.sh` — Automation and bag verification scripts
- `src/f1tenth_gym_ros/maps/Sepang_map.png`, `Sepang_map.yaml`, `Sepang_obs_map.png`, `Sepang_obs_map.yaml` — Sepang track & static obstacle maps
- `src/f1tenth_gym_ros/config/sim.yaml`, `sim_challenge1.yaml` — Simulator configurations
- `src/f1tenth_gym_ros/launch/gym_bridge_launch.py`, `chanchal.rviz`, `set_rviz_title.py` — Launch and RViz configuration
- `final_exam/lap_results_challenge1.txt`, `final_exam/lap_results_4cars.txt` — Recorded 10-lap results

## Evidence checklist
- [x] Sepang map (`Sepang_map.png` & `Sepang_obs_map.png`) and YAML files added.
- [x] Challenge 1 completed: 10/10 clean laps (`lap_results_challenge1.txt`).
- [x] Challenge 2 completed: 10/10 clean laps with 4-car overtaking (`lap_results_4cars.txt`).
- [x] ROS 2 bag recordings verified via `final_exam/verify_bag.sh`.
- [x] Video showing the car driving the track and the terminal result: [https://youtu.be/F5XL3MjjlE4?si=yQ6_G5xj0G-DEkqa](https://youtu.be/F5XL3MjjlE4?si=yQ6_G5xj0G-DEkqa)
- [x] GitHub repository URL: [https://github.com/mdchanchalislam/Final-Project-Reactive-Controller-Competition-in-F1Tenth](https://github.com/mdchanchalislam/Final-Project-Reactive-Controller-Competition-in-F1Tenth)

**Evidence & Bag Recording Note:** All lap times are recorded directly by `final_exam/lap_timer_node.py` with collision monitoring on `/ego_collision` and per-vehicle collision topics (`/<car_name>/collision`). Full ROS 2 bag recordings (`final_exam/bags/`) are verified with `./final_exam/verify_bag.sh` and stored separately due to GitHub file size limits.

## License
This project is licensed under the [MIT License](LICENSE).
