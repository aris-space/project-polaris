# One waypoint of the active mission (part of custom_msgs/Mission).
#
# Published by autonomy_bringup_pkg/mission_manager on /mission/active. Consumers find a waypoint by its
# map position (orca_nav2/IceApproachTaskExecutor matches the Nav2 goal pose to `position`), never by list
# index alone: go_to_waypoint sends a single pose, so the follower's index would be 0.

# What the vehicle does on arrival.
uint8 ACTION_PASS=0      # drive through, no stop (short plain pause)
uint8 ACTION_WAIT=1      # stop and hold position + depth for hold_s
uint8 ACTION_SURFACE=2   # rise until the top sensor touches the surface / ice (at most rise_cap_m), hold
                         # contact for hold_s, descend back to the arrival depth

# Geographic position from the mission file (WGS84, degrees).
float64 latitude
float64 longitude

# Travel depth below the water surface [m, positive down] from the mission file's `depth` column.
# NaN if the row gave an altitude (`alt`, HAE) instead.
float64 depth_m

# Position in the map frame (ENU, metres), relative to the GNSS datum. z = -depth_m for depth rows.
# Only valid when Mission.transformed is true.
geometry_msgs/Point position

uint8 action

# WAIT: hold time [s]. SURFACE: time to hold contact [s]. PASS: unused (0).
float32 hold_s

# SURFACE: maximum rise [m] before the approach is aborted (no contact). Unused otherwise (0).
float32 rise_cap_m
