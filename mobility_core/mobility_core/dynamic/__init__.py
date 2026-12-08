"""Dynamic (online) PID support for changing terrain: measure, then cancel disturbances.

  scorecard  judge a loop or a run (safety limits, performance, A/B against a baseline)
  eso        standalone ADRC (ESO + P/PD, replaces a PID) and the ESO as an add-on to the PID
  slip       slip / stuck detection (rigid-body fit, IMU acceleration and speed checks)
  cbf        safety filter from control barrier functions (heat, roll-away): prototype
  slope      gravity direction from gyro + accelerometer + wheel speed, and the slope
             feedforward duty per drive wheel

Everything here is opt-in and adds to the fixed, verified PID; nothing changes gains.
See mobility_bringup/docs/DYNAMIC_PID.md.
"""
from .scorecard import (ScoreLimits, check_limits, compare, stuck_events,  # noqa: F401
                        trace_metrics)
from .eso import ADRC, ADRCGains, DisturbanceObserver, ESOAddConfig  # noqa: F401
from .slip import SlipConfig, SlipDetector  # noqa: F401
from .slope import (G, SlopeCalibConfig, SlopeCalibrator, SlopeEstimator,  # noqa: F401
                    SlopeEstimatorConfig, SlopeFeedforward, SlopeFFConfig, k_slope_from_fit,
                    k_slope_from_motor)
from .cbf import CbfConfig, CbfFilter  # noqa: F401
from .stall import MotorElec, StallConfig, StallGuard  # noqa: F401
