/**
 * Mission -> CSV for the vehicle (autonomy_bringup_pkg/mission_manager, mission_model.py).
 *
 *   lat,lon,depth,action,hold_s,delta_z_m
 *   # comment lines (the first cell starts with '#')
 *   47.3288941,8.5727030,1.5,pass,,
 *   47.3288889,8.5726639,2.0,wait,30,
 *   47.3288838,8.5726249,1.5,surface,20,1.5
 *
 * - One row per path waypoint. The start point is not a row (the vehicle is launched there);
 *   with a closed loop the start is appended as the last row (standard depth, pass).
 * - depth: metres below the surface (map z = -depth on the vehicle, independent of the datum).
 * - surface: delta_z_m (maximum rise) = the waypoint's depth, i.e. up to the surface / ice.
 * - Safe area and survey area are not exported (nothing on the vehicle uses them yet).
 */
import { Mission } from "./types";

export const CSV_HEADER = "lat,lon,depth,action,hold_s,delta_z_m";

const ll = (v: number) => v.toFixed(7);
const m1 = (v: number) => v.toFixed(1);
const s0 = (v: number) => String(Math.round(v));

/** Why this mission cannot be sent / exported as a vehicle CSV (empty = OK). */
export function csvProblems(mission: Mission): string[] {
  const out: string[] = [];
  if (mission.type !== "waypoints") {
    out.push("Survey missions can't be sent to the vehicle yet — switch to Waypoints.");
  }
  if (mission.path.length === 0) {
    out.push("Add at least one waypoint (Path tool).");
  }
  return out;
}

export function missionToCsv(name: string, mission: Mission, now: Date = new Date()): string {
  const lines = [CSV_HEADER];
  // No commas inside comment text: keeps the comment in the first cell for any CSV reader.
  const clean = (t: string) => t.replace(/[\r\n,]+/g, " ").trim();
  lines.push(`# Mission: ${clean(name) || "Untitled mission"}`);
  lines.push(`# Exported from the Foxglove Mission Planner ${now.toISOString()}`);
  lines.push(
    `# ${mission.path.length} waypoints · standard depth ${m1(mission.defaultDepthM)} m` +
      (mission.closed ? " · loop closed (last row returns to the start)" : ""),
  );
  lines.push("# depth = metres below the surface. Start point = launch position (not a row).");

  for (const w of mission.path) {
    const base = `${ll(w.lat)},${ll(w.lon)},${m1(w.depthM)}`;
    if (w.action === "wait") {
      lines.push(`${base},wait,${s0(w.holdS ?? 0)},`);
    } else if (w.action === "surface") {
      lines.push(`${base},surface,${s0(w.holdS ?? 0)},${m1(w.depthM)}`);
    } else {
      lines.push(`${base},pass,,`);
    }
  }
  if (mission.closed && mission.start && mission.path.length >= 2) {
    lines.push(`${ll(mission.start.lat)},${ll(mission.start.lon)},${m1(mission.defaultDepthM)},pass,,`);
  }
  return `${lines.join("\n")}\n`;
}

/** The file name the vehicle will use (same rule as mission_model.sanitize_name in Python). */
export function vehicleMissionName(name: string): string {
  let stem = name.trim();
  if (stem.toLowerCase().endsWith(".csv")) {
    stem = stem.slice(0, -4);
  }
  const s = stem
    .replace(/[^A-Za-z0-9_-]+/g, "_")
    .replace(/^_+|_+$/g, "")
    .slice(0, 64);
  return s || "mission";
}
