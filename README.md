# robot_arm_ros2

A simulated 5-DOF robot arm (SO-101) that picks up a cube and puts it down somewhere else. Built with ROS 2 Jazzy, Gazebo and `ros2_control`, driven by a C++ node.

(https://github.com/user-attachments/assets/0ed55187-2975-47c1-b5ab-25613e81668d)

## What it does

A C++ node (`commander`) sends joint goals to two `ros2_control` controllers. The arm opens its gripper, moves over a red 3 cm cube, grasps it, lifts, carries it round, lowers and releases it, then returns home. The terminal log shows each step as it finishes.

## What's in it

| Package | What it holds |
|---|---|
| `arm_description` | The arm model (Xacro/URDF and meshes), `ros2_control` setup, controller config, the Gazebo world and launch files |
| `arm_commander` | `commander.cpp`: a C++ action client that runs the pick-and-place sequence |

**How the parts fit together**

- `sim.launch.py` starts Gazebo with the world, spawns the arm and starts the controllers.
- Two `JointTrajectoryController`s run the arm (5 joints) and the gripper (1 joint).
- `commander` sends goals to `/arm_controller/follow_joint_trajectory` and `/gripper_controller/follow_joint_trajectory`, and waits for each to finish before sending the next.
- The `ros2_control` hardware block in the Xacro is what lets the same controllers drive real servos later.

## Requirements

- Ubuntu 24.04 (I use it inside WSL 2 on Windows)
- ROS 2 Jazzy
- Gazebo with the ROS bridge, `ros2_control` and `gz_ros2_control`

On Jazzy, these should cover it (check the names if apt can't find one):

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui
```

## Build and run

```bash
mkdir -p ~/Robotics/arm_ws/src
cd ~/Robotics/arm_ws/src
git clone https://github.com/shardul-kesk/robot_arm_ros2.git
cd ~/Robotics/arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Terminal 1, start the simulation:

```bash
ros2 launch arm_description sim.launch.py
```

Terminal 2, run the pick-and-place (source the same two files first):

```bash
ros2 run arm_commander commander
```

If the commander says "Action server not available", the simulation isn't running or its controllers didn't start.

**Restarting the simulation:** press `Ctrl+C`, then run `pkill -f gz` before launching again. Leftover Gazebo processes stop the controllers from starting.

### Other launch files

| Launch file | What it does |
|---|---|
| `arm_xacro.launch.py` | Arm in RViz with joint sliders (Xacro model) |
| `arm.launch.py` | Same, using the plain URDF |
| `gazebo.launch.py` | Arm in Gazebo, no control |
| `view.launch.py` | A simple test box in RViz |

## Things that went wrong (and what fixed them)

- **Gazebo ran at 5 FPS on WSL.** It was rendering on the CPU. Setting `GALLIUM_DRIVER=d3d12` and `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` moved it to the GPU (about 70 FPS). I added both to `~/.bashrc`.
- **The cube got dragged across the floor.** Lifting in one move pulled it along. Lifting in two smaller stages fixed it.
- **The arm couldn't reach the cube.** With the base on the floor the arm reaches only about 0.3 m, so the cube had to sit within that.
- **Controllers failed to start on a second run.** Leftover Gazebo processes from the last run were the cause, hence the `pkill -f gz` step.
- **Publishing to the trajectory topic dropped messages.** Sending goals through the action interface was reliable, so the commander uses actions.

## Limits

- Simulation only. I haven't run this on a real arm.
- The poses are hand-tuned joint values, found by testing each one by hand and then putting the working numbers into the commander. There is no motion planning (no MoveIt) and no inverse kinematics yet.
- The cube must start at a fixed position. There is no vision.
- The joint effort and velocity limits are placeholders and still need checking against the servo datasheet.

## Next

- Inverse kinematics, so the arm can reach positions I haven't tested by hand
- Checking the joint limits against the real servo specs

## Credits

The arm model comes from [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) (SO-101), used under the Apache-2.0 licence. I fixed the mesh paths and added a dummy root link and a fixed `world` link. I then wrote the Xacro, the `ros2_control` setup, the controller config, the Gazebo world, the launch files and the C++ commander myself.

## Licence

My code is MIT licensed (see `LICENSE`). The SO-101 model files are Apache-2.0, from the project above.
