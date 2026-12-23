# Inspect controller inputs

After configuration, Cartesian and joint controllers expose the read-only
`~/get_controller_state` service (`compliant_controllers_msgs/srv/GetControllerState`).
It returns the command and robot state captured together just before `step()`,
after frame conversion and any CMove overrides. It cannot confirm execution.

Check `available` before using the inputs. Inactive controllers can retain an
older sample. Check the lifecycle state and use `sample_age` only when
`age_valid` is true. The update loop skips capture if the buffer is busy.

After a successful `~/set_compliance_frame` call, inspect a fresh step's
`compliance_frame`, `compliance_frame_enabled` and `control_to_compliance`.
The local name `__compliance__` denotes a virtual offset. Its transform is
captured with the command. The effective Cartesian pose is still expressed
for `control_frame`, independently of the spring point.
