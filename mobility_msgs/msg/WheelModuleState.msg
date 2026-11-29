# Feedback of one wheel module (corner): its steer joint and its drive joint.
# Canonical units and signs (REP-103): steer + = CCW / left, drive + = forward.
# Unknown values are NaN. Docs: mobility_bringup/docs/WHEEL_FEEDBACK.md

uint16 STEER_VALID=1        # steer_* is fresh and usable
uint16 DRIVE_VALID=2        # drive_* is fresh and usable
uint16 STEER_NEW=4          # a new steer measurement arrived since the previous message
uint16 DRIVE_NEW=8          #   (bit clear = the value is a prediction or a repeat)
uint16 HEALTH_REPORTED=16   # the source reports sensor health: MAG_OK / IMU_OK are meaningful
uint16 MAG_OK=32            # steering magnetic (absolute) encoder healthy
uint16 IMU_OK=64            # steering rate sensor healthy
uint16 LIMIT_SWITCH=128     # steering limit switch active

string wheel                          # fl | fr | bl | br
builtin_interfaces/Time sample_time   # when this module's newest data was taken (node clock)
uint32 seq                            # +1 for every new source sample of this module

float64 steer_position                # rad, wrapped to [-pi, pi)
float64 steer_velocity                # rad/s
float64 drive_position                # rad, accumulated (unwrapped) wheel angle
float64 drive_velocity                # rad/s

float32 steer_position_variance       # rad^2
float32 drive_velocity_variance       # (rad/s)^2

float32 steer_effort                  # u actually sent to the actuator, [-1, 1]
float32 drive_effort
float32 steer_current                 # A
float32 drive_current                 # A

uint16 flags
