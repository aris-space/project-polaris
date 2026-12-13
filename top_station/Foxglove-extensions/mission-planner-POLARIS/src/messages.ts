import { Fix } from "./types";

function num(v: unknown): number | undefined {
  if (typeof v === "number" && Number.isFinite(v)) {
    return v;
  }
  if (typeof v === "bigint") {
    return Number(v);
  }
  return undefined;
}

/**
 * Decode a position from sensor_msgs/NavSatFix or foxglove.LocationFix.
 * Both carry `latitude`, `longitude` and a row-major 3x3 `position_covariance`.
 * NavSatFix additionally carries `status.status`.
 */
export function extractFix(message: unknown, receivedAt: number): Fix | undefined {
  if (message == undefined || typeof message !== "object") {
    return undefined;
  }
  const m = message as Record<string, unknown>;
  const lat = num(m.latitude);
  const lon = num(m.longitude);
  if (lat == undefined || lon == undefined) {
    return undefined;
  }
  if (Math.abs(lat) > 90 || Math.abs(lon) > 180 || (lat === 0 && lon === 0)) {
    return undefined;
  }

  let status: number | undefined;
  const st = m.status;
  if (st != undefined && typeof st === "object") {
    status = num((st as Record<string, unknown>).status);
  }

  let hAcc: number | undefined;
  const cov = m.position_covariance as ArrayLike<unknown> | undefined;
  const covType = num(m.position_covariance_type);
  if (cov != undefined && cov.length >= 5 && covType !== 0) {
    const ex = num(cov[0]);
    const ny = num(cov[4]);
    if (ex != undefined && ny != undefined && ex >= 0 && ny >= 0) {
      hAcc = Math.sqrt(Math.max(ex, ny));
    }
  }

  return { lat, lon, status, hAcc, receivedAt };
}

/**
 * Yaw of the vehicle as a compass bearing (deg, 0 = north, clockwise) from nav_msgs/Odometry,
 * geometry_msgs/Pose(WithCovariance)Stamped, sensor_msgs/Imu or foxglove.PoseInFrame.
 * The quaternion is taken as ENU (REP-103: yaw 0 = east, counter-clockwise), like the EKF's
 * /odometry/filtered/global in the map frame.
 */
export function extractHeadingDeg(message: unknown): number | undefined {
  if (message == undefined || typeof message !== "object") {
    return undefined;
  }
  const m = message as Record<string, unknown>;
  const obj = (v: unknown): Record<string, unknown> | undefined =>
    v != undefined && typeof v === "object" ? (v as Record<string, unknown>) : undefined;
  const pose = obj(m.pose);
  const q = obj(obj(obj(pose?.pose)?.orientation) ?? obj(pose?.orientation) ?? obj(m.orientation));
  if (!q) {
    return undefined;
  }
  const x = num(q.x) ?? 0;
  const y = num(q.y) ?? 0;
  const z = num(q.z);
  const w = num(q.w);
  if (z == undefined || w == undefined || x * x + y * y + z * z + w * w < 1e-6) {
    return undefined;
  }
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  const bearing = 90 - (yaw * 180) / Math.PI;
  return ((bearing % 360) + 360) % 360;
}
