# compliant_controllers

Robot-agnostic compliant controllers for ROS 2 using `ros2_control`.

## Architecture

The architecture separates robot dynamics, control data, the control law, and
ROS 2 integration:

- `RobotModel`, provided by `ros2_control_robot_dynamics`, computes end-effector
  kinematics, the Jacobian `J(q)`, mass matrix `M(q)`, Coriolis/centrifugal torques,
  and gravity torques `g(q)` from the robot description and joint state.
- `ControlCommand` carries desired Cartesian or joint targets, stiffness,
  damping, and feedforward inputs in a ROS-independent data structure.
- `ControllerState`, defined in `ControlStates.hpp`, carries current joint
  positions, velocities, measured torques, and end-effector pose.
- `control::AbstractController` defines
  `step(command, current_state, control_output, dt)`: one control-law evaluation
  that writes the output joint torques. Implementations can access the externally
  owned robot model through `setRobotModel(...)` and build as plain shared libraries.
- `GenericCartesianControllerWrapper` and `GenericJointControllerWrapper` are
  the `ros2_control` plugins. They handle lifecycle and ROS communication, read
  hardware state, update the model and control data, call `step(...)`, and apply
  compensation and torque limits before writing effort commands to the hardware.
  Select the implementation library with `impl_library`.

The package includes reference Cartesian and joint impedance implementations.
Robot description loading and Pinocchio-backed dynamics are provided by
`ros2_control_robot_dynamics`. 

This separation keeps controller logic independent of ROS 2 and robot-specific bringup, and supports implementations written in C++ or generated through the [Simulink pipeline](https://github.com/smihael/compliant_controllers_simulink_pipeline).

See [Architecture.md](Architecture.md) for more details.

## Build

Place this repository, `compliant_controllers_msgs`, and
`ros2_control_robot_dynamics` in your ROS 2 workspace and install their dependencies.
From the workspace root, source your ROS distribution and build the package with
its workspace dependencies:

```bash
source /opt/ros/<distro>/setup.bash
colcon build --packages-up-to compliant_controllers --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

For the shared Docker setup, run this from the parent workspace containing its
`Dockerfile`:

```bash
docker build -t compliant-controllers:base .
```

## Robot demos

Robot-specific launch files, controller configurations, Docker Compose services,
and Gazebo/MuJoCo setup live in
[compliant_controllers_demos](https://github.com/smihael/compliant_controllers_demos).
Follow the relevant demo README for hardware or simulator startup. With a controller manager running, inspect its controllers and hardware interfaces. Replace `/controller_manager` with the namespaced path when applicable:

```bash
ros2 control list_controllers --controller-manager /controller_manager
ros2 control list_hardware_interfaces --controller-manager /controller_manager
```

## Cartesian frames

- `header.frame_id` expresses the command in a reference frame.
- `target_frame` names the tool frame being commanded. Set it to the configured
  `control_frame` or a frame rigidly attached to it.
- `control_frame` selects the model TCP. `compliance_frame` sets the spring
  point and gain axes independently.

### Change the compliance frame online

Build `compliant_controllers_msgs` with `SetComplianceFrame.srv` and rebuild the
controller. The active Cartesian impedance controller exposes
`~/set_compliance_frame`. A service request changes the spring point and local
gain axes independently of the pose target. No new URDF link or TF publisher
is needed for the offset point.

Set the pivot 35 mm along the existing hand TCP's Z axis:

```bash
ros2 service call /fr3/cartesian_impedance_controller/set_compliance_frame \
  compliant_controllers_msgs/srv/SetComplianceFrame \
  '{frame_id: fr3_hand_tcp, offset: {translation: {z: 0.035}, rotation: {w: 1.0}}}'
```

The controller resolves a rigid URDF frame or a static TF path from the
control frame once per call. It composes `control_T_parent * parent_T_pivot`.
Use metres and a normalized quaternion. The offset defaults to identity.
Dynamic references and requests during active CMove are rejected.

The existing control-frame reference and numerical gains are retained.
The change is a step, with no interpolation. Switching under load, during
motion, or with nonzero tracking error may cause a torque discontinuity.
Switch while stationary and unloaded with the reference at the measured pose.

Success means queued. Check the effective `control_to_compliance` transform
in a fresh `~/get_controller_state` sample. For a nonidentity offset the
controller reports `__compliance__`, a reserved local target name usable in
CartesianCommand. It is not broadcast to TF. A command to another frame
does not change the spring point. Franka EE and external wrench publishers
are independent of this service.

With the optional FR3 demo tools, after checking the offset, enable free
rotation at the current measured pivot with the following command:

```bash
ros2 run compliant_controllers_tools tcp_pivot.py --namespace /fr3 --frame __compliance__ --send
```

To restore the initial gains at the current pose and then the configured point:

```bash
ros2 run compliant_controllers_tools tcp_pivot.py --namespace /fr3 --reset --send
ros2 service call /fr3/cartesian_impedance_controller/set_compliance_frame \
  compliant_controllers_msgs/srv/SetComplianceFrame '{reset: true}'
```

Reset alone leaves the gains unchanged. Controller reactivation restores
the configured point. To exercise the isolated FR3 mock from this repository
with the demo packages and this build sourced, run
`ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=191 python3 test/compliance_service_mock.py`.

## Payload compensation

Enable `payload_compensation_enabled` and call `~/set_payload` with the extra
load's mass and CoM inertia. `payload_compensation_alpha` controls smoothing.
Use `apply_on_activation` while inactive to preload the torque, or send zero
mass and inertia to clear the load.

## CMove action

Both wrappers expose `/<namespace>/<controller_name>/cmove` with the
`compliant_controllers_msgs/action/CMove` type. Send a pose for the configured
`control_frame`. Set `target.header.frame_id` to the URDF root for an absolute
target, or to the configured control frame for an offset from the measured
start pose. An empty frame also denotes the URDF root.

Translation follows a straight line and orientation follows shortest-path
quaternion interpolation, with a minimum-jerk time profile. Set `duration` in
seconds or use zero to select a duration from the speed limits. The joint
wrapper plans the Cartesian path with IK using the URDF joint limits. The
action uses the controller's existing impedance gains.

The wrapper must be active with fresh, stationary feedback when accepting a
goal. One goal runs at a time. Feedback includes measured pose and reference
progress, and success requires the measured TCP to settle near the target.
Cancellation holds the measured position. Pose commands on the normal
controller topic resume after the action ends and a fresh command arrives.
Check the straight path for clearance before sending a goal. CMove does not
perform collision planning.

## Cartesian command example

`send_cartesian_command.py` sends a Cartesian offset from the current end-effector
pose. Run it with the same ROS domain as the controller and matching namespace and
frames. For the Franka Gazebo demo, this command requests a 5 mm X offset:

```bash
export ROS_DOMAIN_ID=1
ros2 run compliant_controllers send_cartesian_command.py \
  --ros-args -r __ns:=/ \
  -p controller_name:=cartesian_impedance_controller \
  -p base_frame:=fr3_link0 -p ee_frame:=fr3_link8 \
  -p dx:=0.005 -p dy:=0.0 -p dz:=0.0 \
  -p k_lin:=300.0 -p k_rot:=20.0 \
```



## Reference

If you are using this package, consider citing:

```bib
@misc{simonic2026plugplaycomply,
      title={Plug, Play, and Comply: A Modular Framework for Online Variable Impedance with Arbitrarily Oriented Compliance Axes},
      author={Mihael Simoni\v{c} and Xiaocong Li},
      year={2026},
      eprint={2607.22483},
      archivePrefix={arXiv},
      url={https://arxiv.org/abs/2607.22483},
}
```

