# ROS 2 Simple Arm Learning

![ROS 2 Simple Arm in Gazebo and RViz](<assets/Screenshot from 2026-12-09 17-24-28.png>)

![Robot geometry and inverse kinematics joint angles](docs/visualization/visualization.png)

A beginner-friendly ROS 2 project for building and simulating a simple robotic arm from scratch with URDF/Xacro, Gazebo Sim, and RViz.

## Current Features

- A robotic arm with shoulder, elbow, wrist, and two gripper fingers
- URDF/Xacro robot description and 3D visual meshes
- Gazebo worlds with tables and basic objects
- Robot spawning with `ros_gz_sim`
- Simulation clock bridging through `ros_gz_bridge`
- Joint-state feedback through `joint_state_broadcaster`
- Robot and TF visualization in RViz
- Joint trajectory control with `ros2_control` and `gz_ros2_control`
- Friction grasping, detachable-joint experiments, and contact sensing
- Gripper-mounted and fixed table cameras
- RGB-D depth images and point-cloud visualization
- A Python node that sends joint trajectory commands
- An analytical inverse kinematics implementation being developed step by step

## Environment

- Ubuntu 24.04 LTS ARM64
- ROS 2 Jazzy
- Gazebo Harmonic
- RViz 2
- VMware Fusion on Apple Silicon

## Build

```bash
cd ~/Documents/ROS2/ros2-simple-arm-learning

source /opt/ros/jazzy/setup.bash

colcon build \
  --symlink-install \
  --packages-select ros2_simple_arm ros2_simple_arm_py

source install/setup.bash
```

## Run

Launch the robot in the full world:

```bash
env -u WAYLAND_DISPLAY \
QT_QPA_PLATFORM=xcb \
ros2 launch ros2_simple_arm spawn_robot.launch.py \
  world:=world.sdf \
  z:=1.04
```

Launch it in the empty world:

```bash
env -u WAYLAND_DISPLAY \
QT_QPA_PLATFORM=xcb \
ros2 launch ros2_simple_arm spawn_robot.launch.py \
  world:=empty.sdf \
  z:=0.025
```

The project uses the Ogre render engine for better compatibility with VMware Fusion.

In another terminal, source the workspace and run the joint command node:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/ROS2/ros2-simple-arm-learning/install/setup.bash

ros2 run ros2_simple_arm_py send_joint_angles
```

The command node publishes `trajectory_msgs/msg/JointTrajectory` messages on `/arm_controller/joint_trajectory`. The controller executes the trajectory; `/joint_states` reports the resulting joint state, which `robot_state_publisher` uses to update TF.

## Package Structure

```text
ros2-simple-arm-learning/
├── assets/                         # Project screenshots
├── docs/
│   └── visualization/
│       └── visualization.png       # Robot geometry and joint-angle diagram
└── src/
    ├── ros2_simple_arm/
    │   ├── config/                 # Controllers and Gazebo bridges
    │   ├── launch/                 # RViz, Gazebo, and robot launch files
    │   ├── meshes/                 # 3D visual models
    │   ├── rviz/                   # RViz configurations
    │   ├── urdf/                   # Xacro description and Gazebo sensors/plugins
    │   └── worlds/                 # Gazebo world files
    └── ros2_simple_arm_py/
        ├── setup.py                # Python executable registration
        └── ros2_simple_arm_py/
            ├── send_joint_angles.py
            └── inverse_kinematics.py
```

## Inverse Kinematics: From TCP Target to Joint Angles

Inverse kinematics (IK) computes the joint positions required to place the tool center point (TCP) at a desired position and orientation.

This arm has four rotational joints and two prismatic finger joints. The analytical solver computes the four arm angles; the requested gripper state supplies the two finger positions.

### Stage 1 — Define the inputs and coordinate conventions

The input TCP position is expressed in the robot's `base_link` coordinate frame, in meters:

$$
\mathbf{p}_{\mathrm{TCP}}=\begin{bmatrix}x_{\mathrm{TCP}} & y_{\mathrm{TCP}} & z_{\mathrm{TCP}}\end{bmatrix}^{T}.
$$

The orientation input, $\phi$, is the tool's downward angle from the outward horizontal direction in the arm's vertical plane. It corresponds to the Python parameter `gripper_angle`.

- $\phi=0$: the tool points horizontally away from the base axis.
- $\phi=\pi/2$: the tool points vertically downward.
- All joint angles and trigonometric inputs use radians.

For conversion from degrees:

$$
\theta_{\mathrm{rad}}=\theta_{\mathrm{deg}}\frac{\pi}{180}.
$$

The four arm joints are:

| Symbol | Joint | Meaning |
|---|---|---|
| $j_0$ | `shoulder_pan_joint` | Base rotation around the vertical Z axis |
| $j_1$ | `shoulder_lift_joint` | Upper-arm rotation from its upright zero pose |
| $j_2$ | `elbow_joint` | Forearm rotation relative to the upper arm |
| $j_3$ | `wrist_joint` | Tool rotation relative to the forearm |

The top-view diagram shows $j_0$ in the X–Y plane. The side-view diagram shows the remaining geometry in the radial–Z plane after the base has turned toward the target.

The input $\phi$ is an overall tool direction, not the relative wrist joint angle $j_3$. This four-joint model controls TCP position and tool pitch in the radial plane; it does not provide arbitrary six-dimensional end-effector pose control.

The Gazebo spawn height, such as `z:=1.04`, places the whole robot model in the simulation. It is not added to an IK target already expressed in `base_link`. A target measured in Gazebo's global frame must first be transformed into `base_link`.

### Stage 2 — Read the geometric constants from Xacro

| Symbol | Python variable | Measurement | Value |
|---|---|---|---|
| $L_1$ | `upper_arm_length` | Shoulder-lift axis to elbow axis | $0.20\,\mathrm{m}$ |
| $L_2$ | `forearm_length` | Elbow axis to wrist axis | $0.25\,\mathrm{m}$ |
| $L$ | `tool_length` | Wrist axis to TCP | $0.175\,\mathrm{m}$ |
| $h$ | `shoulder_height` | Base origin to shoulder-lift axis, vertically | $0.075\,\mathrm{m}$ |

These are joint-to-joint or joint-to-TCP distances, not necessarily the visible mesh dimensions. The equations assume the model's parallel pitch axes and zero-angle link alignment.

For this model, the shoulder height is the sum of two fixed Z offsets:

$$
h=0.05+0.025=0.075\,\mathrm{m}.
$$

The first offset belongs to `shoulder_pan_joint`; the second belongs to `shoulder_lift_joint`. Update these constants if the Xacro geometry changes. The reference solver's $0.10\,\mathrm{m}$ height does not match these two offsets.

### Stage 3 — Calculate the base angle

Looking down onto the X–Y plane, turn the base toward the target:

$$
\boxed{j_0=\operatorname{atan2}(y_{\mathrm{TCP}},x_{\mathrm{TCP}})}.
$$

`atan2` preserves the target's quadrant and handles a zero X coordinate. The expression $\arctan(y/x)$ loses quadrant information and divides by zero when $x=0$.

When both X and Y are zero, the target does not determine a unique base heading. A complete solver should explicitly choose a heading, such as the current base angle, or reject this ambiguous input.

### Stage 4 — Calculate the TCP's horizontal radius

The horizontal distance from the base rotation axis to the TCP is:

$$
\boxed{r_{\mathrm{TCP}}=\sqrt{x_{\mathrm{TCP}}^{2}+y_{\mathrm{TCP}}^{2}}}.
$$

This corresponds to `radial_tcp = math.hypot(x_tcp, y_tcp)`. It is a horizontal distance, not the three-dimensional distance to the TCP.

### Stage 5 — Split the wrist-to-TCP segment into projections

In the diagram, W is the wrist. A is the intersection of the horizontal line through W and the vertical line through the TCP. Triangle W–A–TCP is right-angled at A.

The horizontal projection W–A is:

$$
\boxed{d_r=L\cos\phi}.
$$

Python variable: `tool_horizontal`.

The downward projection A–TCP is:

$$
\boxed{d_{\mathrm{down}}=L\sin\phi}.
$$

Python variable: `tool_downward`.

The angle $\phi$ has its vertex at W, not at A. For the usual downward-pointing tool these projections are nonnegative; the formulas retain their signs for other orientations.

### Stage 6 — Find the wrist relative to the shoulder

Moving backward from the TCP to the wrist removes the horizontal tool projection:

$$
\boxed{r_W=r_{\mathrm{TCP}}-d_r}.
$$

The wrist is above the TCP by $d_{\mathrm{down}}$, so its height relative to the base is:

$$
z_W=z_{\mathrm{TCP}}+d_{\mathrm{down}}.
$$

The two-link arm starts at the shoulder-lift axis S. Subtract the shoulder height to express the wrist relative to S:

$$
\boxed{z_{\mathrm{rel}}=z_{\mathrm{TCP}}+d_{\mathrm{down}}-h}.
$$

In Python, $r_W$ is `radial_wrist` and $z_{\mathrm{rel}}$ is `vertical_wrist`. A positive $z_{\mathrm{rel}}$ means the wrist is above the shoulder; a negative value means it is below. Neither quantity measures distance along an arm link. Preserve the sign of $r_W$ as well.

### Stage 7 — Calculate shoulder-to-wrist distance and check reach

The straight auxiliary segment S–W has length:

$$
\boxed{c=\sqrt{r_W^2+z_{\mathrm{rel}}^2}}.
$$

Python variable: `wrist_distance`.

The triangle with side lengths $L_1$, $L_2$, and $c$ can exist only if:

$$
\boxed{\lvert L_1-L_2\rvert\le c\le L_1+L_2}.
$$

For this robot:

$$
0.05\,\mathrm{m}\le c\le0.45\,\mathrm{m}.
$$

Reject a target outside this interval, allowing a small floating-point tolerance near the endpoints. Passing this check establishes geometric reach only; joint limits and collisions can still make a target invalid. At the interval boundaries, the links are collinear and the configuration is singular.

### Stage 8 — Calculate the shoulder-to-wrist direction

Let $\alpha$ be the angle from the outward horizontal ray through S to the auxiliary segment S–W:

$$
\boxed{\alpha=\operatorname{atan2}(z_{\mathrm{rel}},r_W)}.
$$

This is the direction toward the wrist. It is neither the upper-arm joint angle nor the tool angle $\phi$.

### Stage 9 — Use the law of cosines to find the shoulder triangle angle

Let $\gamma$ be the interior angle at S between the upper arm S–E and the auxiliary segment S–W.

Applying the law of cosines to the opposite side $L_2$:

$$
L_2^2=L_1^2+c^2-2L_1c\cos\gamma.
$$

Therefore:

$$
\boxed{\gamma=\arccos\left(\frac{L_1^2+c^2-L_2^2}{2L_1c}\right)}.
$$

After the reach check, clamp the computed cosine to $[-1,1]$ before calling `acos` to handle floating-point roundoff. Clamping does not replace the reach check.

### Stage 10 — Convert the shoulder geometry into joint angle j1

Choose the branch where E lies above the directed segment S–W, as illustrated. The upper arm's angle above the horizontal is:

$$
\theta_{\mathrm{upper}}=\alpha+\gamma.
$$

In this Xacro model, $j_1=0$ places the upper arm vertically upward. Its angle is measured from the vertical zero direction, giving:

$$
\boxed{j_1=\frac{\pi}{2}-\alpha-\gamma}.
$$

The formula selects one IK branch. The other elbow configuration requires a different sign choice and must be checked independently against limits and collisions.

### Stage 11 — Calculate the elbow interior angle and joint angle j2

Let $\eta$ be the interior angle at E between E–S and E–W. Applying the law of cosines to the opposite side $c$:

$$
c^2=L_1^2+L_2^2-2L_1L_2\cos\eta.
$$

Thus:

$$
\boxed{\eta=\arccos\left(\frac{L_1^2+L_2^2-c^2}{2L_1L_2}\right)}.
$$

Clamp this cosine to $[-1,1]$ after checking reach as well.

The elbow joint is zero when the upper arm and forearm continue straight in the same direction. At that pose, the triangle's interior angle is $\pi$, so:

$$
\boxed{j_2=\pi-\eta}.
$$

The reference ray for $j_2$ is the straight continuation of S–E beyond E. That dashed ray must be collinear with S–E.

### Stage 12 — Calculate the wrist angle j3

The shoulder, elbow, and wrist pitch rotations accumulate around parallel Y axes. With the model's zero-angle alignment, a horizontal tool requires a total rotation of $\pi/2$. Pointing downward by $\phi$ requires:

$$
j_1+j_2+j_3=\frac{\pi}{2}+\phi.
$$

Solve for the wrist joint:

$$
\boxed{j_3=\frac{\pi}{2}+\phi-j_1-j_2}.
$$

The reference ray for $j_3$ is the straight continuation of E–W beyond W. It must be collinear with the forearm. In contrast, $\phi$ is measured from the horizontal ray W–A. Changing shoulder or elbow angle therefore changes the wrist compensation required to preserve $\phi$.

### Stage 13 — Set the fingers and validate the output

The example gripper presets are:

$$
d_L=d_R=
\begin{cases}
0.04\,\mathrm{m}, & \text{open},\\
0.01\,\mathrm{m}, & \text{closed preset}.
\end{cases}
$$

The closed preset is a commanded position, not confirmation of a successful grasp. Each value describes one finger joint's displacement, not the full gap between the fingers.

Return joint positions in the controller's exact joint-name order:

$$
\boxed{\mathbf{q}=\begin{bmatrix}j_0 & j_1 & j_2 & j_3 & d_L & d_R\end{bmatrix}}.
$$

| Index | Joint |
|---|---|
| 0 | `shoulder_pan_joint` |
| 1 | `shoulder_lift_joint` |
| 2 | `elbow_joint` |
| 3 | `wrist_joint` |
| 4 | `left_finger_joint` |
| 5 | `right_finger_joint` |

Reject non-finite inputs/results, invalid gripper states, and any joint target outside the applicable Xacro and controller limits. Do not silently clip a joint angle: clipping changes the resulting TCP position. A valid endpoint also does not guarantee a collision-free path to it.

### Stage 14 — Verify the result with forward kinematics

Forward kinematics reconstructs the TCP from the calculated angles. Define:

$$
\theta_1=j_1,\qquad
\theta_2=j_1+j_2,\qquad
\theta_3=j_1+j_2+j_3.
$$

For this model's zero-angle vertical alignment:

$$
r_{\mathrm{FK}}=L_1\sin\theta_1+L_2\sin\theta_2+L\sin\theta_3,
$$

$$
z_{\mathrm{FK}}=h+L_1\cos\theta_1+L_2\cos\theta_2+L\cos\theta_3.
$$

Rotate the radial coordinate back into X–Y:

$$
x_{\mathrm{FK}}=r_{\mathrm{FK}}\cos j_0,\qquad y_{\mathrm{FK}}=r_{\mathrm{FK}}\sin j_0.
$$

Recover the tool angle, accounting for equivalent angles modulo $2\pi$:

$$
\phi_{\mathrm{FK}}=j_1+j_2+j_3-\frac{\pi}{2}.
$$

The reconstructed position should match the requested position within numerical tolerance. A useful position-error measure is:

$$
e_p=\sqrt{(x_{\mathrm{FK}}-x_{\mathrm{TCP}})^2+(y_{\mathrm{FK}}-y_{\mathrm{TCP}})^2+(z_{\mathrm{FK}}-z_{\mathrm{TCP}})^2}.
$$

This verifies the analytical geometry; it does not measure the simulated robot's tracking error. Actual tracking must be assessed from joint feedback and TF.

### Worked example

Use the base-frame target and horizontal tool direction:

$$
\mathbf{p}_{\mathrm{TCP}}=\begin{bmatrix}0.4 & 0.2 & 0.15\end{bmatrix}^{T}\,\mathrm{m},
\qquad\phi=0.
$$

The intermediate results are approximately:

| Quantity | Result |
|---|---|
| $r_{\mathrm{TCP}}$ | $0.447214\,\mathrm{m}$ |
| $d_r$ | $0.175000\,\mathrm{m}$ |
| $d_{\mathrm{down}}$ | $0\,\mathrm{m}$ |
| $r_W$ | $0.272214\,\mathrm{m}$ |
| $z_{\mathrm{rel}}$ | $0.075000\,\mathrm{m}$ |
| $c$ | $0.282357\,\mathrm{m}$ |
| $\alpha$ | $0.268849\,\mathrm{rad}$ |
| $\gamma$ | $1.039472\,\mathrm{rad}$ |
| $\eta$ | $1.341032\,\mathrm{rad}$ |

The four joint angles are:

$$
\boxed{\begin{bmatrix}j_0 & j_1 & j_2 & j_3\end{bmatrix}
\approx\begin{bmatrix}0.463648 & 0.262475 & 1.800560 & -0.492239\end{bmatrix}\,\mathrm{rad}}.
$$

For the open gripper, append $d_L=d_R=0.04\,\mathrm{m}$. Substituting the unrounded arm angles into the forward equations reconstructs $(0.4,0.2,0.15)\,\mathrm{m}$, with tool angle $0$ up to floating-point error.

### Stage 15 — Send the validated joint target

Once the solver and its checks are complete, use its returned list as `JointTrajectoryPoint.positions`, matching `JointTrajectory.joint_names`. Set the arrival time through `time_from_start` and publish the enclosing `JointTrajectory` message to `/arm_controller/joint_trajectory`.

An IK target specifies an endpoint. The trajectory controller interpolates joint motion; this does not automatically produce a straight TCP path or perform obstacle avoidance. Collision-aware path planning is a later learning stage with MoveIt.

## Learning Goals

This repository documents my progress in learning:

- Robot links and joints
- URDF and Xacro
- Gazebo simulation
- ROS 2 and Gazebo topic bridging
- Joint-state publishing
- TF and RViz visualization
- ROS 2 Control and joint trajectory commands
- Camera frames, RGB-D sensing, and point clouds
- Analytical inverse and forward kinematics
- MoveIt motion planning

## Credits

Based on the [MOGI-ROS Simple Arm](https://github.com/MOGI-ROS/Week-9-10-Simple-arm) learning project.