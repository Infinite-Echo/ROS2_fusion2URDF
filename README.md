# ROS2_fusion2URDF
Note: This started as a fork of syuntoku14/fusion2urdf, but I decided to detach from upstream since I rewrote everything. 

This is a Fusion 360 script that exports a design to a ROS2 description package containing the URDF (xacro), meshes, a launch file, an RViz config, and a Gazebo world. It has a command UI for selecting options, base_link, material coefficients, and more. This exporter was written to work for ROS2 Humble with Gazebo Fortress but could easily be modified (code or the output) to support other distros. 

## What is supported

- Windows and macOS
- As-built joints:

  | Fusion joint | URDF joint |
  |---|---|
  | Rigid | `fixed` |
  | Revolute with a minimum and maximum limit | `revolute` |
  | Revolute without both limits | `continuous` |
  | Any other type | `fixed` (not supported yet) |

- Rigid groups (exported as `fixed` joints)
- Nested components and joints inside of subassemblies
- Multiple copies of the same component or subassembly, including external references
- Mass, center of mass, and inertia from the physical materials
- Material colors (textures are replaced with white)
- Joint friction and damping
- Material contact coefficients (Mu, Kp, Kd)
- Lower resolution collision meshes

## Installation

1. Download or clone this repo.
2. In Fusion, open `Scripts and Add-Ins` (Shift+S).
3. Click the `+` button and add the `ROS2_fusion2URDF` folder that is inside of the repo (the one containing `ROS2_fusion2URDF.py`).

The script needs NumPy and PyYAML. If they are missing, the script asks to install them the first time it runs. Fusion may freeze briefly. They are installed to `ROS2_fusion2URDF/_deps`, so Fusion's own Python is not modified.

## Preparing the design

- Connect the components with **as-built joints** or **rigid groups**. Regular joints and assembly constraints are not exported.
- Every component must be connected to the base link, either directly or through other components.
- The joints can not form a loop because URDF does not support them.
- Joints between a component and the root component are ignored.
- If two components share both a joint and a rigid group, the joint is used.
- To add a subassembly that has moving joints inside of it to a rigid group, select the component inside of it that should be attached instead of the whole subassembly.
- Give each component a physical material so that its mass, inertia, and color are correct.
- Optional: Add a construction point on the ground below the robot to use as `base_footprint`.

## Exporting

1. Open the design and run `ROS2_fusion2URDF` from `Scripts and Add-Ins`.
2. In the `Basic` tab:
    - `Robot Name`: Use lowercase letters, numbers, and underscores since it is also used for the ROS2 package name.
    - `Select Base Link`: The component to use as `base_link`.
    - `Export Path`: The folder to create the package in.
3. Optional: In the `Advanced` tab, select a construction point to use as `base_footprint`.
4. Optional: In the `Simulation` tab, set the collision mesh refinement, joint dynamics, and material contact coefficients. The joint dynamics and contact coefficients can be saved to a file and loaded again later.
5. Click `OK`.

The package is exported to `<robot_name>_description`. The script shows a message if any components were not connected to the base link or have an impossible inertia. Other warnings are in Fusion's `Text Commands` window.

### Names

Link and joint names come from the component and joint names in Fusion. 

- The base link is always named `base_link`.
- Spaces in component names are replaced with underscores.
- If a name is used more than once, a number is added to the copies (`wheel_link`, `wheel_2_link`).
- Joints created from rigid groups are named after the components they connect (`base_to_cover_joint`).
- Joints with the same name in Fusion share the same friction and damping values.

## Using the package in ROS2

Copy the package into the `src` folder of a workspace, then run the following from the workspace folder (if you have never used rosdep, run `sudo rosdep init` and `rosdep update` first):

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
ros2 launch <robot_name>_description display.launch.py
```

This opens the robot in Gazebo and RViz. Launch arguments:

- `rviz:=false`: Launch without RViz.
- `world:=/absolute/path/to/world.sdf`: Use a different Gazebo world. The world must include the physics, user commands, and scene broadcaster plugins like `worlds/base_world.sdf` does.
- `model:=/absolute/path/to/robot.xacro`: Use a different robot description.

The launch file connects these topics between Gazebo and ROS2: `/clock`, `/joint_states`, `/cmd_vel`, `/odom`, `/tf`, `/scan`, and `/scan/points`. The exported robot only includes a joint state publisher plugin, so drive, joint controller, and sensor plugins must be added to `src/urdf/gazebo.xacro` before the robot can move or publish sensor data.

## Troubleshooting

| Problem | Fix |
|---|---|
| Components were not exported | Connect them to the rest of the robot with an as-built joint or rigid group. |
| Components have an impossible inertia, or the robot does not appear in Gazebo | Check the physical material and the bodies of the listed components. Bodies converted from meshes can cause this. |
| A joint forms a loop | Remove or suppress one of the joints in the loop. |
| A component is red in RViz | The component has no material. Assign one to the component. |
| A joint turns the wrong way | Flip the joint in Fusion and export again. |
