# RB3302 Final Project

This ROS 2 Jazzy project uses Cartographer for mapping and Nav2 for waypoint navigation. The mission manager reads landmark coordinates, publishes the initial pose and sends one goal at a time. If a goal fails, it stops the robot and ends the mission.

## Workspaces

- [robot_ws](robot_ws/src) contains the robot model, startup launch files and sensor drivers.
- [student_ws](student_ws/README.md) contains the build and launch instructions for mapping and navigation.
- [lab_snapshot](lab_snapshot) preserves four files that differed on the lab robot. The two robot backups contained identical source files and maps. Paths inside this directory are relative to `student_ws`.

## Run the waypoint mission

Clone into the directory used by the launch instructions and the mission manager.

```bash
git clone https://github.com/FallenZYJ/RB3302.git ~/rb3302_final_proj_code
```

Follow the [workspace instructions](student_ws/README.md) to build both workspaces and start the robot and navigation stack. The mission manager expects [landmarks.yaml](student_ws/maps/landmarks.yaml) at `/home/ubuntu/rb3302_final_proj_code/student_ws/maps/landmarks.yaml`. Adjust the path in [mission_manager.py](student_ws/src/mission_manager/mission_manager/mission_manager.py) if your home directory differs.

Check the starting square, heading in degrees and target list in `main()` against the map before running the mission. The saved route starts at X and visits I, A, N and T.

```bash
source ~/rb3302_final_proj_code/student_ws/install/setup.bash
ros2 run mission_manager mission_manager
```
