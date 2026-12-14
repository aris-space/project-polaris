# Mission execution status for UIs, latched on /mission/progress by autonomy_bringup_pkg/mission_control.
# `text` is the one-line summary shown to the operator ("Going to waypoint 2 of 8 · 12.4 m").

uint8 STATE_IDLE=0
uint8 STATE_STARTING=1      # run / go-to started: arming, switching to GUIDED, sending the goal
uint8 STATE_NAVIGATING=2    # driving to waypoint `current`
uint8 STATE_AT_WAYPOINT=3   # arrived at `current`, executing its task (see phase)
uint8 STATE_HOLDING=4       # go-to finished: armed + GUIDED holding at the waypoint
uint8 STATE_STOPPING=5      # stop / abort requested, waiting for the run to end
uint8 STATE_FINISHED=6      # mission ended (see reached / missed)
uint8 STATE_STOPPED=7       # stopped by the operator, vehicle holds position (armed + GUIDED)
uint8 STATE_ABORTED=8       # aborted by the operator, MANUAL + disarmed
uint8 STATE_FAILED=9        # the run failed (see text / log)

std_msgs/Header header
uint8 state
string mode                 # "run" (all waypoints), "go_to" (one waypoint) or "" (idle)
string mission_id
string mission_name
int32 current               # 1-based mission waypoint number, 0 = none
int32 total                 # waypoints of the active mission
int32[] reached             # 1-based numbers of the waypoints reached in this run
int32[] missed              # 1-based numbers Nav2 gave up on
float32 distance_m          # distance to the current goal (NaN if unknown)
uint8 phase                 # WaypointTaskState.PHASE_* at the current waypoint
float32 phase_elapsed_s
float32 phase_duration_s
string text                 # one-line summary for the operator
string[] log                # last output lines of the running script
bool nav2_active
bool armed
string px_mode              # Pixhawk mode from the heartbeat ("" = no heartbeat)
