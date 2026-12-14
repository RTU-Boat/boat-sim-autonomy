# RTU Boat Autonomy Simulator

Unity-based development simulator for the RTU autonomous surface vessel being
prepared for the 2027 Njord Challenge. The project provides the vessel model,
water and buoy physics, competition marker assets, camera viewpoints, and a
starting point for ROS 2 integration.

The autonomy and perception nodes live in the separate
[`RTU-Boat/boat-autonomy`](https://github.com/RTU-Boat/boat-autonomy)
repository.

The primary scene includes differential thrust, a Windows ROS 2 bridge, a front RGB-D sensor, and repeatable validation trials. Calibration against the loaded physical vessel requires water-test measurements.

## Requirements

Use the versions recorded by the project whenever possible:

- Windows 10 or Windows 11, x86-64
- Unity Hub
- **Unity 6000.0.38f1** (`82314a941f2d`)
- DirectX 11/12-capable GPU
- 16 GB RAM recommended
- Git

The project uses Unity's High Definition Render Pipeline (HDRP) 17.0.3. A
dedicated GPU is recommended. Lower the render resolution and HDRP quality when
using older GPUs such as the GTX 1050 Ti.

The bundled Ros2ForUnity libraries are:

- Ros2ForUnity 1.3.0
- ROS 2 Humble
- standalone Windows x86-64 build

Ubuntu and macOS native ROS libraries are not included in this repository.

## Getting started

Clone the repository:

```powershell
git clone https://github.com/RTU-Boat/boat-sim-autonomy.git
cd boat-sim-autonomy
```

In Unity Hub:

1. Install Unity `6000.0.38f1` from the Unity archive if it is not already
   available.
2. Select **Add project from disk**.
3. Choose the `Autonomous Boat` directory inside this repository.
4. Allow Unity to restore the packages and import the assets.
5. Open `Assets/OutdoorsScene.unity`.
6. Check the Console for compilation or missing-reference errors before entering
   Play mode.

Do not open the repository root as the Unity project. The Unity project root is:

```text
Boat-Sim-Unity/Autonomous Boat/
```

## Scenes

| Scene | Purpose |
| --- | --- |
| `Assets/OutdoorsScene.unity` | Primary outdoor boat and buoyancy scene |
| `Assets/OutdoorsScene-Burzujs.unity` | Alternate development copy of the outdoor scene |

`OutdoorsScene.unity` should become the canonical test scene. Changes from the
alternate scene should be reviewed and deliberately merged rather than allowing
both scenes to diverge.

## Current controls

In the primary scene, use the arrows for throttle and steering, drag the left mouse button to orbit, scroll to zoom, and press C to switch views. The onboard sensor renders independently of the selected view.

| Play-mode key | Trial |
| --- | --- |
| F5 | Two motion runs with neutral float, straight acceleration, coast, turn, and tilt release |
| F6 | Three calm-water gate missions followed by three at 0.25 m/s lateral current |
| F7 | Replay timestamped motor efforts from the Boat Trial component's Replay Csv path |
| F8 | One buoy centered, left and right, then centered under low backlighting and partial occlusion |
| F9 | Drop the hull from 2 m above its start height, let it settle, then tilt and release |
| F10 | Interrupt odometry, suppress incoming commands, and disable autonomous mode during a straight leg |

## Project structure

```text
Autonomous Boat/
├── Assets/
│   ├── OutdoorsScene.unity
│   ├── OutdoorsScene-Burzujs.unity
│   ├── Props/                  Boat and competition marker models
│   ├── Ros2ForUnity/           Bundled ROS 2 Humble Unity integration
│   ├── Scripts/                Boat, buoyancy, camera, and bridge scripts
│   └── Settings/               HDRP and rendering configuration
├── Packages/                   Unity package manifest and lock file
└── ProjectSettings/            Unity 6000.0.38f1 project configuration
```

Important project scripts:

| Script | Responsibility |
| --- | --- |
| `Floaters.cs` | Distributed vessel buoyancy and water damping |
| `buoyFloaters.cs` | Buoy flotation and damping |
| `Movement.cs` | Differential motor-position force prototype |
| `BoatSimpleDifferential.cs` | Manual and velocity-feedback control of the two motor forces |
| `BoatCameraFollow.cs` | Orbiting boat camera |
| `CameraCycle.cs` | Switches between configured cameras |
| `ROS2.cs` | ROS mode, velocity demands, odometry and test mission publishing |
| `BoatSensor.cs` | Paired RGB and optical-axis depth images |
| `BoatTrial.cs` | Scenario resets, actuator replay and ground-truth traces |

## Running the validation trials

1. **Capture the original baseline.** From this repository run `python validation/prepare_baseline.py ../boat-baseline` with a new output directory. Open the exported Unity project, select OutdoorsScene and enter Play for 65 simulation seconds. The exporter uses revision `68bd95b`, resolves its script naming conflict, substitutes a timed arrow-key sequence, and records two runs using the original forces. The Unity Console prints the baseline directory.
2. **Build the current ROS packages.** From a sourced Humble workspace containing the companion repository, run `colcon build --packages-up-to boat_control py_aiproc` and source the resulting install setup. Install the companion Python model requirements in the ROS environment.
3. **Start the two nodes in separate terminals.** Run `ros2 launch boat_control waypoint_controller.launch.py`. Run `ros2 run py_aiproc ai --ros-args -p model_dir:=/absolute/path/to/boat-autonomy/models -p detections_csv:=/absolute/path/to/new-detections.csv`. The output CSV uses a new filename per recording. Use the same ROS domain for the nodes and Unity. Use the normal ROS wall clock.
4. **Open the current OutdoorsScene on Windows.** Enter Play and focus the Game view. F5, F7 and F9 work without ROS. For F6, F8 and F10, allow DDS discovery first. A gate crosses world X = 8 m between markers centered at Z = ±2 m. The two waypoints take the hull through the opening and then left. Every series resets the hull, motor targets and trial clock. The gate series additionally reloads the waypoint mission. Cross-current acts on submerged hull drag. Each gate run ends at rest or at the 90 s simulation-time limit.
5. **Score the output.** The Console prints the trial directory under Unity's persistent data path. Run `python score_trials.py PATH_TO_TRIAL --detections PATH_TO_DETECTIONS_CSV`. Omit the detection argument for motion-only trials. Each run has settings, a trajectory, and a camera truth CSV. F10 also writes interruption-to-neutral times or a timeout phase in `link.csv`.

### Measurements and calibration

The trajectory includes simulation seconds, last odometry ROS timestamp, pose quaternion, world linear and angular velocity, both applied motor efforts, controller status, and water depth at the bow and stern probes. Gate clearance approximates the hull with its rendered local bounding box and each buoy with a horizontal radius. Score the full hull crossing and minimum estimated clearance together. A missing stopping-distance value means the trace did not record sustained rest after mission completion. Compare the first four seconds of unpowered drift across the calm and current runs.

The camera check uses the saved front mount, a 640 × 384 image, and a provisional 90° horizontal field of view. Adjust mount, resolution and field of view from the onboard calibration, and match the perception node's `horizontal_fov_deg` parameter. Bearing is positive to image right. Depth is along the optical axis. Truth uses projected marker centers inside the image. A surface measurement can therefore be closer than the center by part of the buoy radius. F8 records three unobstructed runs followed by a low backlight run and a partially occluded run. Inspect real buoy photographs from matching distances for the same failure cases. The report counts unprocessed frames separately from missed detections and gives signed bearing, optical-axis depth, and horizontal range errors.

For measured motor replay, enter a CSV with the header `time_s,port,starboard`, increasing seconds and normalized efforts in [-1,1]. Commands hold until the next sample. End the recording with a neutral sample and allow for coast-down. For a motion series, pass `--baseline PATH_TO_BASELINE` to compare speed with the original traces. For motor replay, use `--measured VESSEL.csv` with elapsed seconds and horizontal velocity components in columns `t,vx,vz`. Align both recordings at the first motor command. The scorer interpolates over the shared time interval and reports speed RMSE. Compare coast distance and late-turn diameter with the real trial, then validate on a second recording. Set acceptance limits from measurements on the loaded vessel.

### ROS interface

| Topic | Message | Behavior |
| --- | --- | --- |
| /boat/state/odometry | nav_msgs/Odometry | Pose in odom and twist in base_link, published each physics tick |
| /boat/cmd_vel_autonomy | geometry_msgs/Twist | Forward m/s and left yaw rad/s. A zero command releases thrust. Commands expire after 0.5 s of wall time. |
| /boat/mode/autonomous | std_msgs/Bool | Selects ROS or manual motor control and clears previous demands on change |
| /boat/mission/waypoints | nav_msgs/Path | Waypoints in odom, issued by the trial runner |
| /boat/autonomy/status | std_msgs/String | Controller state recorded with the motor outputs |
| /rgb, /depth | sensor_msgs/Image | Same capture stamp and optical frame, rgb8 and little-endian 16UC1 millimetres. Zero depth is invalid. |

Unity X/Z/Y maps to ROS X/Y/Z for position and linear velocity. Angular vectors acquire an additional minus sign because the conversion changes handedness. The bow is local Unity +X and port is +Z. Unity uses a monotonic wall-time command watchdog. The ROS node also stops on stale odometry.

## Development rules

- Keep `OutdoorsScene.unity` usable after every merged change.
- Do not commit `Library`, `Temp`, `Logs`, build outputs, IDE caches, or local
  Unity user settings.
- Commit matching `.meta` files for every Unity asset.
- Use SI units at the ROS boundary: metres, seconds, metres per second, and
  radians per second.
- Do not put competition logic inside Unity. Unity simulates the environment and
  vehicle; the same ROS autonomy nodes should control both simulation and
  hardware.
- Add deterministic tests for coordinate conversion, command timeout, and sensor
  encoding before relying on the simulator for controller validation.

## Safety

Simulator success does not prove that a controller is safe for the physical
boat. Commands must pass through the autonomy safety supervisor and the
ArduPilot adapter before reaching real actuators. Physical testing additionally
requires working RC takeover, physical and remote kill switches, a communications
watchdog, restrained initial tests, and an operator ready to intervene.

## License

A repository-wide license has not yet been selected. Do not redistribute project
assets or third-party content until their licenses and attribution requirements
have been reviewed.
