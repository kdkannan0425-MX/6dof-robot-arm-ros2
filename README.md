# 6-DOF robot arm for vision-guided pick and place

**Dinesh Kannan K** · Mechatronics engineering

[Run the interactive sorting cell](https://dinesh-mechatronics.pages.dev/#pick-place) · [Inspect the robot description](arm.urdf) · [View the CAD file](arm-gripper.step)

A camera checks each bottle on an indexing conveyor. A six-axis arm with a parallel gripper sends green caps to packing and diverts other bottles to rework. The interactive demo runs in a browser without an account or installation.

![Rendered CAD geometry and top view of the gripper paths to packing and rework](arm-preview.png)

## Run a batch

Open the [live demo](https://dinesh-mechatronics.pages.dev/#pick-place) or open `index.html` from a local copy of this repository. Choose **Test 6 bottles** and watch the camera frame, conveyor encoder and six joint traces. Switch to **Top view** to compare the two paths. Pause and drag the scene to inspect the gripper.

| Input | Expected result |
| --- | --- |
| Four green caps | Four packed |
| One red cap and one missing cap | Two sent for rework |

For a manual test, reset the cell, switch off **Auto feed** and queue a bottle. Change the belt speed during a transfer to check how the conveyor stops at the pickup point.

## How the cell works

1. The simulated camera produces a 200 × 156 pixel image. The detector uses bright pixels on the bottle rim to find its centre, then samples a 13 × 13 patch to classify the cap.
2. The encoder tracks belt travel from inspection to pickup. The measured lateral offset adjusts the gripper target.
3. The inverse kinematics solver keeps the gripper vertical during the transfer. It interpolates between approach, grip, lift, transfer and release poses. Forward kinematics supplies the tool coordinates shown on screen.
4. The path overlay uses 14 precomputed trajectories derived from ROS 2 Jazzy transforms. The two destinations each have seven pickup offsets. The diagram above shows the centred case.

The browser simulates the camera, joint states and conveyor. Grasping is scripted. The model has estimated inertias and collision geometry. Use it only in simulation on a ROS domain isolated from physical controllers.

## Source files

| File | Purpose |
| --- | --- |
| [arm.js](arm.js) and [cell.js](cell.js) | Kinematics, inspection, sequencing, ROS path samples and Three.js scene |
| [arm.urdf](arm.urdf) and [meshes.zip](meshes.zip) | Six revolute joints, two finger slides and 23 STL meshes extracted by CMake |
| [arm-gripper.step](arm-gripper.step) | CAD assembly for the arm and gripper |
| [playback.py](playback.py) and [arc-track.json](arc-track.json) | Two-transfer ROS 2 example, 35.6 seconds at 50 Hz |
| [gazebo.launch.py](gazebo.launch.py) and [controllers.yaml](controllers.yaml) | Experimental Gazebo Harmonic launch and trajectory controller |

## Reproduce the checks

Run these from the repository root with Python 3 and Node.js 18 or later. No package installation is needed for the tests.

```sh
python3 check_model.py
node cell_checks.cjs
node cell_scene_test.cjs
```

The model check validates mesh references, trajectory timing and position limits. The control tests cover 148 synthetic images and 30 transfers at five speed settings. The scene test exercises camera controls, resizing and transforms with a mock renderer. These checks do not establish physical accuracy.

## ROS 2 Jazzy playback

With ROS 2 Jazzy, rclpy, sensor_msgs and robot_state_publisher installed, run the following in **each** terminal from the repository root. Use an unused local domain.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=91
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Run the publisher, playback and inspection commands in separate terminals.

```bash
# Terminal 1
ros2 run robot_state_publisher robot_state_publisher arm.urdf

# Terminal 2
python3 playback.py

# Terminal 3
ros2 topic echo /joint_states --once
ros2 topic echo /tf --once
```

Joint angles are in radians and finger positions are in metres. The ROS example replays the arm only. The conveyor and camera are part of the browser demo.

### Optional Gazebo experiment

The Gazebo launch and contact physics have not been validated. Stop direct playback and the separate state publisher first. With colcon, ros_gz, gz_ros2_control and ros2_controllers installed, run the following in the isolated environment above.

```bash
colcon build --base-paths . --packages-select dinesh_arm_demo
source install/setup.bash
ros2 launch dinesh_arm_demo gazebo.launch.py
```

In another terminal, source the same workspace and check `ros2 control list_controllers`. Only in the isolated simulator, once the joint state broadcaster and trajectory controller are active, run `python3 playback.py --gazebo`.

Three.js is distributed with its [MIT licence](THREE-LICENSE.txt).
