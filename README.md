# VEGABOT — Autonomous Mobile Robot

VEGABOT is a ROS 2 and Gazebo-based autonomous mobile robot project. It brings together differential-drive control, robot description and simulation, sensor integration, mapping, localization, and navigation.

> **Project status:** This repository is under active development. Features, launch files, and setup instructions may change.

## Project components

The ROS 2 packages are under `src/`:

- `vegabot_bringup` — launch files for simulated and real robot configurations.
- `vegabot_controller` — robot control and joystick launch/configuration.
- `vegabot_description` — robot model and Gazebo launch resources.
- `vegabot_localization` — localization launch and configuration.
- `vegabot_mapping` — SLAM launch and configuration.
- `vegabot_navigation` — navigation launch and configuration.
- `vegabot_media` and `vegabot_scripts` — supporting project resources and scripts.

## Requirements

- ROS 2 with a working `colcon` workspace.
- Gazebo and the ROS 2 packages required by the project.
- For real-robot operation: the robot hardware and its configured serial devices. The real-robot launch currently defaults to `/dev/ttyUSB1` for the ESP32 and `/dev/ttyUSB0` for the RPLIDAR; adjust device settings for your machine.

Install any missing ROS dependencies from the workspace with `rosdep` before building.

## Build

From the repository root:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

Start the simulation launch:

```bash
ros2 launch vegabot_bringup simulated_robot.launch.py
```

Start the real-robot launch (only with the hardware connected and configured):

```bash
ros2 launch vegabot_bringup real_robot.launch.py
```

The real-robot launch supports `use_slam`, `serial_port`, and `map_name` arguments. Check the launch files and package configuration for current defaults and available options.

## Development notes

This project is evolving. Verify the launch configuration, robot hardware connections, and sensor settings before running on a physical robot. Contributions and issue reports are welcome.

## License

License information has not yet been specified in this repository.
