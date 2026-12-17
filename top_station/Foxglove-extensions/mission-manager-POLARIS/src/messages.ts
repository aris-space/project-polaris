// Decoding of the autonomy topics this panel shows. All defensive: messages come from the
// bridge or a recording, fields may be missing, int arrays may be typed arrays.

export const CATALOG_TOPIC = "/mission_manager/catalog";
export const ACTIVE_TOPIC = "/mission/active";
export const PROGRESS_TOPIC = "/mission/progress";

export const SRV = {
  load: "/mission_manager/load",
  refresh: "/mission_manager/refresh",
  activateNav2: "/mission_control/activate_nav2",
  run: "/mission_control/run",
  goTo: "/mission_control/go_to",
  stopHold: "/mission_control/stop_hold",
  abort: "/mission_control/abort",
} as const;

/** custom_msgs/MissionWaypoint ACTION_* */
export type Action = "pass" | "wait" | "surface";
const ACTIONS: Action[] = ["pass", "wait", "surface"];

export type Waypoint = {
  lat: number;
  lon: number;
  /** m below the surface; undefined = altitude row. */
  depthM: number | undefined;
  action: Action;
  holdS: number;
  riseCapM: number;
};

export type CatalogEntry = {
  name: string;
  file: string;
  path: string;
  source: string;
  valid: boolean;
  error: string;
  waypoints: Waypoint[];
};

export type ActiveMission = {
  id: string;
  name: string;
  /** file name of the source path */
  file: string;
  transformed: boolean;
  waypoints: Waypoint[];
};

/** custom_msgs/MissionProgress STATE_* */
export const STATE = {
  IDLE: 0,
  STARTING: 1,
  NAVIGATING: 2,
  AT_WAYPOINT: 3,
  HOLDING: 4,
  STOPPING: 5,
  FINISHED: 6,
  STOPPED: 7,
  ABORTED: 8,
  FAILED: 9,
} as const;
export const STATE_LABEL = [
  "Idle",
  "Starting",
  "Navigating",
  "At waypoint",
  "Holding",
  "Stopping",
  "Finished",
  "Stopped",
  "Aborted",
  "Failed",
];

/** custom_msgs/WaypointTaskState PHASE_* */
export const PHASE = {
  IDLE: 0,
  PAUSE: 1,
  WAIT: 2,
  RISE: 3,
  HOLD: 4,
  REAPPROACH: 5,
  DESCEND: 6,
} as const;
export const PHASE_LABEL = [
  "",
  "passing",
  "waiting",
  "surfacing",
  "holding at the ice",
  "re-approaching",
  "descending",
];

export type Progress = {
  state: number;
  mode: string;
  missionId: string;
  missionName: string;
  current: number;
  total: number;
  reached: number[];
  missed: number[];
  distanceM: number | undefined;
  phase: number;
  phaseElapsedS: number;
  phaseDurationS: number;
  text: string;
  log: string[];
  nav2Active: boolean;
  armed: boolean;
  pxMode: string;
  /** receive time [ms] */
  at: number;
};

/** A run is in progress (buttons that start something are disabled). */
export function isRunning(p: Progress | undefined): boolean {
  return (
    p != undefined && p.state >= STATE.STARTING && p.state <= STATE.STOPPING
  );
}

type Rec = Record<string, unknown>;
const rec = (v: unknown): Rec | undefined =>
  v != undefined && typeof v === "object" ? (v as Rec) : undefined;
const str = (v: unknown): string => (typeof v === "string" ? v : "");
const num = (v: unknown, d = 0): number =>
  typeof v === "number" && Number.isFinite(v)
    ? v
    : typeof v === "bigint"
      ? Number(v)
      : d;
const list = (v: unknown): unknown[] =>
  Array.isArray(v)
    ? v
    : ArrayBuffer.isView(v)
      ? Array.from(v as unknown as ArrayLike<unknown>)
      : [];

export function parseWaypoints(v: unknown): Waypoint[] {
  return list(v).flatMap((w) => {
    const r = rec(w);
    if (!r) {
      return [];
    }
    const depth =
      typeof r.depth_m === "number" && Number.isFinite(r.depth_m)
        ? r.depth_m
        : undefined;
    return [
      {
        lat: num(r.latitude),
        lon: num(r.longitude),
        depthM: depth,
        action: ACTIONS[num(r.action)] ?? "pass",
        holdS: num(r.hold_s),
        riseCapM: num(r.rise_cap_m),
      },
    ];
  });
}

export function parseCatalog(msg: unknown): CatalogEntry[] | undefined {
  const m = rec(msg);
  if (!m || !("entries" in m)) {
    return undefined;
  }
  return list(m.entries).flatMap((e) => {
    const r = rec(e);
    if (!r) {
      return [];
    }
    return [
      {
        name: str(r.name),
        file: str(r.file),
        path: str(r.path),
        source: str(r.source),
        valid: r.valid === true,
        error: str(r.error),
        waypoints: parseWaypoints(r.waypoints),
      },
    ];
  });
}

export function parseActive(msg: unknown): ActiveMission | undefined {
  const m = rec(msg);
  if (!m || typeof m.name !== "string") {
    return undefined;
  }
  const source = str(m.source);
  return {
    id: str(m.id),
    name: m.name,
    file: source.split("/").pop() ?? source,
    transformed: m.transformed === true,
    waypoints: parseWaypoints(m.waypoints),
  };
}

export function parseProgress(msg: unknown, at: number): Progress | undefined {
  const m = rec(msg);
  if (!m || typeof m.text !== "string") {
    return undefined;
  }
  const dist = num(m.distance_m, NaN);
  return {
    state: num(m.state),
    mode: str(m.mode),
    missionId: str(m.mission_id),
    missionName: str(m.mission_name),
    current: num(m.current),
    total: num(m.total),
    reached: list(m.reached).map((x) => num(x)),
    missed: list(m.missed).map((x) => num(x)),
    distanceM: Number.isFinite(dist) ? dist : undefined,
    phase: num(m.phase),
    phaseElapsedS: num(m.phase_elapsed_s),
    phaseDurationS: num(m.phase_duration_s),
    text: m.text,
    log: list(m.log).map((x) => str(x)),
    nav2Active: m.nav2_active === true,
    armed: m.armed === true,
    pxMode: str(m.px_mode),
    at,
  };
}

export function formatDepth(w: Waypoint): string {
  return w.depthM == undefined ? "alt" : `${w.depthM.toFixed(1)} m`;
}

export function formatAction(w: Waypoint): string {
  switch (w.action) {
    case "wait":
      return `wait ${w.holdS.toFixed(0)} s`;
    case "surface":
      return `surface ${w.holdS.toFixed(0)} s · cap ${w.riseCapM.toFixed(1)} m`;
    case "pass":
      return "pass";
  }
}
