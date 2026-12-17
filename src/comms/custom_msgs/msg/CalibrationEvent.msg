# One calibration event, stamped. Publishers use a latched (TRANSIENT_LOCAL, depth 1) QoS so that a bag
# started later still receives the last event WITH its time (ros2 bag record adapts to latched publishers).
#
# Used for: the IMU yaw offset (imu_yaw_correction), the Xsens gyro-bias estimation (calibration_monitor)
# and the topside unit heading (calibration_monitor + sbl_heading_calibration / sbl_heading_set).

# stamp = when this event became final (node clock = Jetson clock, same as the sensor stamps).
std_msgs/Header header

# What was calibrated, e.g. "imu_yaw_offset", "xsens_gyro_bias", "sbl_topside_heading".
string name

# Outcome / state, e.g. ok, warn_turned, warn_crab, aborted, running, triggered, startup, set_by_parameter,
# observed, changed, written.
string status

# The resulting value (NaN if the calibration has no value, e.g. the Xsens gyro-bias estimation).
float64 value

# Unit of value, e.g. "deg"; empty if value is NaN.
string unit

# Measurement window (zero if not applicable): first and last sample used, or the interval in which a
# change happened.
builtin_interfaces/Time window_start
builtin_interfaces/Time window_end

# Optional extras as a JSON object (number of samples, source, previous value, ...).
string detail
