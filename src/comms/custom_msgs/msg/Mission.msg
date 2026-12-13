# The active mission, owned by autonomy_bringup_pkg/mission_manager.
#
# Published latched (TRANSIENT_LOCAL, depth 1) on /mission/active whenever a mission is loaded or uploaded
# and whenever the GNSS datum changes (the map frame is anchored at the current datum, so the waypoints are
# re-transformed). Mission starters read it once when a run starts.

# frame_id = "map"; stamp = when the waypoints were transformed (or loaded, if not transformed yet).
std_msgs/Header header

# Unique per load / upload / re-transform. A starter can log it; it changes whenever `position` values do.
string id

# Mission name (file name without .csv) and the file it was read from.
string name
string source

# False until the GNSS datum has locked: then latitude/longitude/depth are valid but `position` is not,
# and a mission must not be started.
bool transformed

# Datum the positions are relative to (WGS84 degrees, HAE metres). NaN while not transformed.
float64 datum_lat
float64 datum_lon
float64 datum_alt

MissionWaypoint[] waypoints
