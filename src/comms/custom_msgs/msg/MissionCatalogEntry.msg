# One mission file known to mission_manager (part of custom_msgs/MissionCatalog).
#
# Lists every file the vehicle could load, so a UI can show its waypoints before loading it.
# Waypoints are NOT transformed to the map (position is zero): only /mission/active is.

string name        # mission name (file name without extension)
string file        # file name, e.g. "sbl_line_goldbach.csv"; pass it to /mission_manager/load
string path        # absolute path on the vehicle
string source      # "builtin" (package missions/ folder) or "uploaded" (mission_manager upload_dir)
bool valid         # false: the file does not parse; see error
string error
MissionWaypoint[] waypoints
