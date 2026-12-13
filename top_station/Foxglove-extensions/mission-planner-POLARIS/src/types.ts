export type LatLon = { lat: number; lon: number };

/** What the vehicle does when it reaches a waypoint. */
export type WaypointAction = "pass" | "wait" | "surface";

/**
 * A path waypoint. `depthM` is metres below the surface (positive down).
 * `action` defaults to "pass"; `holdS` is used by wait / surface.
 */
export type Waypoint = LatLon & { depthM: number; action?: WaypointAction; holdS?: number };

/** Standard depth for new waypoints when a mission doesn't set one. */
export const DEFAULT_DEPTH_M = 1.5;
/** Same limit as MAX_DEPTH in config_pkg/constants.py. */
export const MAX_DEPTH_M = 30;
/** Depth step of the −/+ buttons. */
export const DEPTH_STEP_M = 0.5;

/** Clamp to 0..MAX_DEPTH_M and round to 0.1 m; non-numbers become `fallback`. */
export function clampDepth(n: unknown, fallback = DEFAULT_DEPTH_M): number {
  const v = Number(n);
  if (!Number.isFinite(v)) {
    return fallback;
  }
  return Math.round(Math.min(MAX_DEPTH_M, Math.max(0, v)) * 10) / 10;
}

/** "1.5 m" */
export function formatDepth(m: number): string {
  return `${m.toFixed(1)} m`;
}

export const DEFAULT_HOLD_S = 10;
export const MAX_HOLD_S = 3600;

/** waypoints = click-to-add path from the start; survey = an area to be surveyed. */
export type MissionType = "waypoints" | "survey";

export type Mission = {
  type: MissionType;
  /** Safe-area polygon vertices (open ring, no repeated first point). */
  safeArea: LatLon[];
  /** True once the operator finished drawing the polygon (>= 3 vertices). */
  safeClosed: boolean;
  /** Mission start; the path is anchored here. */
  start: LatLon | null;
  /** Waypoints after the start point, in order. */
  path: Waypoint[];
  /** Close the loop: last waypoint connects back to the start. */
  closed: boolean;
  /** Standard depth (m) given to every new waypoint; existing waypoints keep their own. */
  defaultDepthM: number;
  /** Survey-area polygon vertices (survey missions). */
  survey: LatLon[];
  /** True once the survey polygon is finished (>= 3 vertices). */
  surveyClosed: boolean;
};

export const EMPTY_MISSION: Mission = {
  type: "waypoints",
  safeArea: [],
  safeClosed: false,
  start: null,
  path: [],
  closed: false,
  defaultDepthM: DEFAULT_DEPTH_M,
  survey: [],
  surveyClosed: false,
};

/** A named mission stored in the layout. */
export type SavedMission = {
  id: string;
  name: string;
  mission: Mission;
  /** ms since epoch */
  savedAt: number;
};

export type Tool = "pan" | "safe" | "start" | "path" | "survey";

/** Polygons drawn vertex by vertex. */
export type PolygonKind = "safe" | "survey";

/** plan = edit the mission, watch = view only. */
export type PanelMode = "plan" | "watch";

export type Basemap = "osm" | "satellite" | "custom";

export type MapView = { lat: number; lon: number; zoom: number };

/** One localisation topic shown on the map. */
export type PositionSource = {
  id: string;
  topic: string;
  /** Short name for the legend, e.g. "EKF", "RTK", "SBL". Empty = the topic. */
  label: string;
  color: string;
  visible: boolean;
  /**
   * Orientation for the marker arrow: nav_msgs/Odometry, a Pose(WithCovariance)Stamped or
   * sensor_msgs/Imu in an ENU frame (yaw 0 = east, CCW). Empty = no arrow (plain dot).
   */
  headingTopic: string;
};

/** How a source's history is drawn: dots per fix + thin line (default), dots only, line only. */
export type TrailStyle = "points+line" | "points" | "line";

export const HEADING_SCHEMAS = [
  "nav_msgs/msg/Odometry",
  "nav_msgs/Odometry",
  "geometry_msgs/msg/PoseStamped",
  "geometry_msgs/PoseStamped",
  "geometry_msgs/msg/PoseWithCovarianceStamped",
  "geometry_msgs/PoseWithCovarianceStamped",
  "sensor_msgs/msg/Imu",
  "sensor_msgs/Imu",
  "foxglove.PoseInFrame",
  "foxglove_msgs/msg/PoseInFrame",
];

/** Colours given to new sources, in order (distinct on street and satellite maps). */
export const SOURCE_COLORS = ["#f5a524", "#22c55e", "#e879f9", "#38bdf8", "#f87171", "#a3e635"];
export const MAX_SOURCES = 6;

export type Config = {
  mode: PanelMode;
  mission: Mission;
  /** Name of the mission currently being edited ("" = untitled). */
  missionName: string;
  /** Saved mission the current one was loaded from / saved to, if any. */
  activeMissionId: string | null;
  missions: SavedMission[];
  basemap: Basemap;
  customTileUrl: string;
  /**
   * Localisation sources shown on the map (each its own marker + trail), to compare topics.
   * The FIRST one is the primary: Follow / Center on vehicle use it.
   */
  sources: PositionSource[];
  /** "all" keeps every trail point (thinned by vehicleMinSpacing), "last" keeps vehicleHistory points. */
  vehicleHistoryMode: "all" | "last";
  vehicleHistory: number;
  /** New trail points closer than this (m) to the previous one are skipped. */
  vehicleMinSpacing: number;
  trailStyle: TrailStyle;
  followVehicle: boolean;
  gnssTopic: string;
  showGnss: boolean;
  view: MapView | null;
};

export const DEFAULT_CONFIG: Config = {
  mode: "plan",
  mission: EMPTY_MISSION,
  missionName: "",
  activeMissionId: null,
  missions: [],
  basemap: "osm",
  customTileUrl: "",
  sources: [
    {
      id: "src-1",
      topic: "/gps/filtered/global",
      label: "EKF",
      color: "#f5a524",
      visible: true,
      headingTopic: "/odometry/filtered/global",
    },
  ],
  vehicleHistoryMode: "all",
  vehicleHistory: 500,
  vehicleMinSpacing: 0.2,
  trailStyle: "points+line",
  followVehicle: false,
  gnssTopic: "/fix",
  showGnss: true,
  view: null,
};

/** A decoded position fix from NavSatFix or foxglove.LocationFix. */
export type Fix = {
  lat: number;
  lon: number;
  /** NavSatFix status.status (-1 no fix, 0 fix, 1 SBAS, 2 GBAS). Undefined for LocationFix. */
  status?: number;
  /** Horizontal 1-sigma accuracy in metres from the covariance diagonal, if known. */
  hAcc?: number;
  /** Receive time (ms since epoch, wall clock) for staleness display. */
  receivedAt: number;
};

/** Message schemas the panel can decode positions from. */
export const POSITION_SCHEMAS = [
  "sensor_msgs/msg/NavSatFix",
  "sensor_msgs/NavSatFix",
  "foxglove.LocationFix",
  "foxglove_msgs/msg/LocationFix",
  "foxglove_msgs/LocationFix",
];
