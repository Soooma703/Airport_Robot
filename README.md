# Airport_Robot

A simulation of the "A-method" (all-wheel lift towing), in which a TriOrb BASE moves cage carts in an airport cargo warehouse.
Isaac Sim on Windows runs the warehouse and the robot. ROS 2 in WSL2 controls the robot through the TriOrb API.

The TriOrb BASE backs a lift dolly, which has no drive motor, under a cage cart. The dolly lifts the cart, and the TriOrb tows both together.
One robot does these five transports in a row.

| No. | Route |
|---|---|
| 1 | Unloading area → belt-conveyor infeed |
| 2 | Belt-conveyor infeed → unloading area (empty cart) |
| 3 | X-ray exit → storage |
| 4 | Storage → ULD build-up station |
| 5 | ULD build-up station → unloading area (empty cart) |

## Requirements

- Windows 11 and Isaac Sim 6.2. The steps below assume it is installed in `C:\isaacsim`. If it is somewhere else, change `ISAAC_ROOT` in `scripts/run_isaac_sim.bat`.
- Ubuntu 22.04 on WSL2 with ROS 2 Humble

WSL must be able to reach the Windows side at `127.0.0.1` (tested with WSL mirrored networking).

## How to run

1. Start Isaac Sim on Windows. A window opens and waits for the ROS side to connect.

   ```powershell
   .\scripts\run_isaac_sim.bat
   ```

2. Start the ROS side in WSL2. The first run builds the workspace automatically.

   ```bash
   ./scripts/run_ros_wsl.sh
   ```

The five transports take about 15 minutes of simulation time.

### Options

| Command | Option | What it does |
|---|---|---|
| `run_isaac_sim.bat` | `--headless` | Run without a window |
| | `--selftest` | Run all transports without ROS and write the result to `selftest_report.txt` |
| | `--max-time 600` | Stop after 600 seconds of simulation time |
| | `--port 24200` | Change the connection port (use `isaac_port:=24200` on the ROS side) |
| | `--roof` | Show the roof |
| `run_ros_wsl.sh` | `mission:=false` | Do not start the transports, so you can use the API yourself |
| | `rviz:=false` | Do not start RViz |

## Structure

| Path | Contents |
|---|---|
| `isaac/triorb_sim.py` | Main simulation program |
| `isaac/layout.py` | Warehouse layout and dimensions |
| `isaac/models.py`, `meshkit.py`, `scene_builder.py` | Shapes of the equipment and cage carts, and scene building |
| `isaac/triorb_body.py` | Shape of the TriOrb body |
| `isaac/official_model.py`, `towed_dolly.py` | Loading of the lift dolly model, and physics of the towed dolly |
| `assets/official_model/urdf` | 3D model of the lift dolly |
| `isaac/replay_tow.py` | Makes 3D videos from a recorded run |
| `ros2_ws/src/triorb_sim_bridge` | ROS 2 nodes (see the next table) |
| `ros2_ws/src/TriOrb-ROS2-Types` | Official TriOrb ROS 2 types |
| `scripts/check_routes.py` | Checks that the routes do not hit walls, equipment or other cage carts |
| `scripts/tow_figs.py`, `plot_flow.py`, `compose_videos.py`, `render_*.py` | Make figures, pictures and videos |
| `scripts/build_tow_deck.py` | Makes the PowerPoint file from the figures, pictures and videos |
| `scripts/build_flow_deck.py`, `build_model_slide.py` | PowerPoint scripts for the earlier version with a rigid hitch. `build_tow_deck.py` also uses parts of `build_flow_deck.py` |
| `scripts/test_*.py`, `plan_preview.py`, `dump_plan.py` | Tests of dolly reversing and of the routes |

| ROS 2 node | Role |
|---|---|
| `isaac_link` | Connects Isaac Sim and ROS 2 over TCP |
| `api_emulator` | Accepts TriOrb API commands in place of the real robot |
| `a_method_mission` | Runs the five transports in order. The steps are in `routes.py`. Path planning that takes the dolly into account is in `tow_planner.py` |

## Main topics

All names start with `/triorb01`.

| Direction | Topic | Type | Content |
|---|---|---|---|
| Command | `drive/run_vel` | `triorb_drive_interface/TriorbRunVel3` | Velocity command (used for all towing) |
| Command | `drive/run_lifter` | `std_msgs/String` | `up` / `down` |
| Command | `drive/wakeup` | `std_msgs/Empty` | Motor on |
| Published | `vslam/robot_pose` | `triorb_drive_interface/TriorbPos3` | Position (10 per second) |
| Published | `robot/status` | `triorb_static_interface/RobotStatus` | Robot state (2 per second) |
| Published | `lifter/result` | `std_msgs/String` | Lift finished |

To drive the robot by hand, start the ROS side with `mission:=false`, then run this in another WSL terminal:

```bash
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
ros2 topic pub -1 /triorb01/drive/wakeup std_msgs/msg/Empty
ros2 topic pub -r 10 /triorb01/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

## Run records and figures

Every run is recorded in `logs/flow_<date_time>/`. Make the figures and videos as follows.

```bash
# WSL (needs numpy and matplotlib)
python3 scripts/tow_figs.py logs/flow_<date_time> --lang en
```

```powershell
# Windows (needs ffmpeg)
C:\isaacsim\python.bat isaac\replay_tow.py --log logs\flow_<date_time> --out logs\replay_tow
```

```bash
# WSL (adds the map and the time to the videos)
python3 scripts/compose_videos.py logs/flow_<date_time> logs/replay_tow --out docs/videos_official
```

To make the PowerPoint file, make the figures and videos above, then the model pictures, then the file itself (needs python-pptx).

```powershell
C:\isaacsim\python.bat scripts\render_model.py
```

```bash
python3 scripts/build_tow_deck.py --log logs/flow_<date_time> --lang en
```

Use `--lang ja` for Japanese figures and slides.

To change the routes or cart positions, edit `routes.py` and `layout.py`, then check for collisions before running.

```powershell
C:\isaacsim\python.bat scripts\check_routes.py
```

## Results (2026-12-29)

All five transports finished in one run through ROS 2.

| Item | Value |
|---|---|
| Time and distance | 14.6 minutes, 254 m (32 m of it in reverse) |
| Position error when a cart is put down | 10 mm at most |
| Hitch angle | 20° at most (design range ±25°) |
| Smallest gap to walls, equipment and other carts | 25 cm |

## Assumptions and open points

- **TriOrb shape**: No CAD model is published, so the shape is a reconstruction from published dimensions and official product pictures. The length and the drive centre are estimates.
- **Rear dolly wheels**: The two rear wheels are held straight. In the design model all four are free casters, but then the dolly drifts sideways when it is pushed back. Set `PARAM["rear_lock"]` in `towed_dolly.py` to 0 for four free casters.
- **Cage cart**: The outer size is 1,000 × 800 × 1,700 mm. The 150 mm underside height and the caster positions are assumptions and have not been measured.
- **Mass**: Dolly 40 kg, cage cart 30 kg and cargo 60 kg are assumptions.
- **Position**: The simulation uses exact positions. Camera position error is not included.
- **Hitch angle**: It is read directly from the simulation. The real robot needs an angle sensor at the pin.
- **Obstacles behind**: Obstacles are not detected while reversing.
- **Warehouse dimensions and cart positions**: These are estimated from a floor plan, and some positions are provisional.

## Third-party code

`ros2_ws/src/TriOrb-ROS2-Types` is a copy of [TriOrb-Inc/TriOrb-ROS2-Types](https://github.com/TriOrb-Inc/TriOrb-ROS2-Types) (commit `ce8845a`, Apache License 2.0). The license is in `LICENSE` in that folder.
