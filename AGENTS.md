# Repository Guidelines

## Project Structure

- This repository contains several ROS 2 Humble workspaces: `ros2_swarm/`,
  `ros2_marvelmind/`, and `ros2_robomaster/`.
- ROS packages live under each workspace's `src/` directory.
- `swarm_docker_img/` contains container definitions, and
  `swarm_ansible_deploy/` contains deployment automation.
- Put shared documentation in `docs/`. Keep package-specific files with their
  package.

## Working Conventions

<!-- - This machine does not have ROS 2 installed. Do not run builds, source ROS
  setup files, or invoke ROS/colcon commands on this machine. Limit local
  verification to non-ROS static checks unless the user explicitly provides a
  ROS-capable environment. -->

- Prefer concise, compact code when it remains clear and readable.
- Do not over-comment every event, every heuristic, every empirical test. Just change the lilnes of code with brief explanation if needed.
- Do not expand simple logic across many lines purely for aesthetics or formatting.
- Simple functions, callbacks, conditionals, and expressions may be written as one-liners when their intent is immediately obvious.
- Avoid excessive vertical spacing, unnecessary intermediate variables, and needless helper functions.
- Do not introduce abstractions solely to make the code look more structured.
- Prefer the simplest readable implementation over a more verbose or "clean-looking" version.
- Match the compactness of the surrounding codebase rather than reformatting existing code into a more expanded style.
- When both versions are equally readable, prefer the version with fewer lines.

- The bounding box in `virtual_spacecraft.yaml` is a guidance target, not a hard
  constraint: rebound firings are force-limited, so the virtual spacecraft is
  expected to overshoot past a wall during a bounce before reversing. Define the
  box once in the top-level `/**` block so guidance and visualization stay in sync.

- RoboMaster camera calibration (env-v1.1.1 drivers, `camera_source robomaster`): the
  default `nodes:=calibrate` launch is very slow on this camera. It needs every corner
  still to 2 px across 0.2 s (gimbal jitter and H.264 noise break that), 8 % novelty
  against every earlier view, and the whole 9x6 board (23 mm squares) visible in the
  wide-angle 640x360 image. Its hints are throttled to one per 3 s. Run the node directly
  with looser capture limits instead; accuracy is still guarded by outlier rejection and
  `max_rms` 1.0 (RM5 got RMS 0.17 px with 15 views). Prop the board up rather than
  holding it. Replace RM5/serial per robot:
  ```
  ssh -t -i ~/.ssh/ansible robomaster5@192.168.50.105 'docker exec -it robot5-drivers bash -c "source /root/ws/install/setup.bash; ros2 run swarm_camera calibrate_node --ros-args -r __ns:=/RM5 -p still_px:=4.0 -p novelty:=0.05 -p num_views:=15 -p robomaster_output_file:=/root/ws/config/calibration/159CKCH0070F8S/159CKCH0070F8S_robomaster_cam_cal_{width}x{height}.yaml -p output_file:=/root/ws/config/calibration/159CKCH0070F8S/159CKCH0070F8S_usb_cam_cal_{width}x{height}.yaml"'
  ```
  Then copy the yaml from `/opt/robomaster/drivers_config/calibration/<serial>/` on the Pi
  into `swarm_ansible_deploy/drivers_config/calibration/<serial>/` (deploy only seeds it,
  never overwrites one made on the Pi).

###############################################################################

- Make focused changes and preserve the existing package layout and style.
- Do not edit generated `build/`, `install/`, or `log/` directories.
- Keep ROS node, topic, frame, parameter, and executable names backward
  compatible unless a rename is explicitly requested.
- Keep the per-robot controller/node wiring identical in both
  `launch_centralized_swarm.py` and `launch_decentralized_agent.py`. They share
  the same node blocks; decentralized is the production target (one per PI),
  centralized is the sim finalizer, and they must stay behaviourally identical.
  Any enable/disable, parameter, or node change in one must be mirrored in the other.
- When adding a Python ROS node, update the package's `setup.py` entry points
  and dependencies in `package.xml` as needed.
- When adding messages or services, update the relevant `CMakeLists.txt` and
  `package.xml`.
- Avoid hardware assumptions in reusable logic. Expose robot-specific values
  through ROS parameters or configuration files where practical.
- Prefer simple implementations without overthinking.
