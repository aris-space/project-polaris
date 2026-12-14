# What orca_nav2/IceApproachTaskExecutor is doing at a waypoint, on /mission/task_state.
#
# Published on every phase change and at 2 Hz while the executor runs (Nav2 calls it on arrival).
# mission_control combines it with the Nav2 action feedback into /mission/progress.

uint8 PHASE_IDLE=0
uint8 PHASE_PAUSE=1        # plain pause (PASS waypoint, or no mission waypoint matched)
uint8 PHASE_WAIT=2         # WAIT: holding position + depth for duration_s
uint8 PHASE_RISE=3         # SURFACE: rising until contact (at most rise cap)
uint8 PHASE_HOLD=4         # SURFACE: holding contact for duration_s
uint8 PHASE_REAPPROACH=5   # SURFACE: contact lost during the hold, rising again
uint8 PHASE_DESCEND=6      # SURFACE: descending back to the arrival depth
uint8 PHASE_DONE=7         # waypoint task finished; Nav2 goes on to the next waypoint
uint8 PHASE_FAILED=8       # waypoint task failed or was aborted (/mission/abort_task)

std_msgs/Header header
string mission_id          # Mission.id the waypoint was matched in ("" = no mission)
int32 mission_index        # 0-based index in the mission, -1 = no waypoint matched
int32 follower_index       # Nav2 waypoint_follower index (0 for a single go-to goal)
uint8 phase
float32 elapsed_s          # time in the current phase
float32 duration_s         # planned duration (WAIT / HOLD), 0 if open-ended
string detail              # free text, e.g. "contact lost, re-approaching"
