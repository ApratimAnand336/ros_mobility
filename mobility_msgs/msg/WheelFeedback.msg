# Canonical wheel feedback from the domain adapter to the controller (/mobility/wheel_feedback).
# /mobility/joint_states (sensor_msgs/JointState) carries the same values as a mirror.
# Docs: mobility_bringup/docs/WHEEL_FEEDBACK.md

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_MOCK=1
uint8 SOURCE_GAZEBO=2
uint8 SOURCE_UNITY=3
uint8 SOURCE_REAL=4

std_msgs/Header header        # stamp = the time this feedback stands for (same as the JointState
                              #   mirror); frame_id = base_link
uint8 source
uint32 seq                    # +1 per published message
WheelModuleState[] modules    # one per wheel that has data; look up by `wheel`
