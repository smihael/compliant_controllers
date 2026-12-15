# Inspect controller inputs

After configuration, Cartesian and joint controllers expose the read-only
`~/get_controller_state` service (`compliant_controllers_msgs/srv/GetControllerState`).
It returns the command and robot state captured together just before `step()`,
after frame conversion and any CMove overrides. It cannot confirm execution.

Check `available` before using the inputs. Inactive controllers can retain an
older sample. Check the lifecycle state and use `sample_age` only when
`age_valid` is true. The update loop skips capture if the buffer is busy.
