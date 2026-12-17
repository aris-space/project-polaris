"""Mission files: parsing, WGS84 -> map ENU, datum checks, file handling. No ROS imports.

Used by mission_manager (the single owner of the active mission) and, through
load_wgs84_points_to_waypoints.process_mission, by the mission starter's --file override.
Kept free of rclpy / messages so it can be unit-tested anywhere (test/test_mission_model.py).

Mission CSV
-----------
Header row, then one row per waypoint. Lines whose ``lat`` cell starts with ``#`` are comments.

Required: ``lat``, ``lon`` (WGS84 degrees) and ``alt`` and/or ``depth``:

- ``depth`` - metres below the water surface (positive down). Waypoint z = -depth.
  Independent of the GNSS datum altitude, because map z is the pressure depth
  (surface = 0). Preferred.
- ``alt`` - metres, WGS-84 ellipsoidal height (HAE, same as /fix and /gnss_datum),
  NOT MSL. Waypoint z = alt relative to the datum. Used for z only when ``depth`` is
  empty on that row.

Optional, per row:

- ``action`` - ``pass`` (drive through), ``wait`` (stop, hold position + depth for
  hold_s) or ``surface`` (rise until the top sensor touches the surface / ice, at most
  delta_z_m, hold contact for hold_s, descend back).
- ``hold_s`` - seconds (wait: required; surface: default 1 s).
- ``delta_z_m`` - surface: maximum rise in metres before the approach aborts
  (default: the row's depth, else 0.3 m).
- Legacy, used only when there is no ``action`` cell: ``up_down``
  (1/true/yes/y/on -> surface, else pass; alias ``vertical_bump``). A row with
  ``up_down`` 0/empty and an explicit ``hold_s`` is a wait.
"""

from __future__ import annotations

import csv
import io
import json
import math
import os
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple

ACTION_PASS = 0
ACTION_WAIT = 1
ACTION_SURFACE = 2
ACTION_BY_NAME = {'pass': ACTION_PASS, 'wait': ACTION_WAIT, 'surface': ACTION_SURFACE}
ACTION_NAMES = {v: k for k, v in ACTION_BY_NAME.items()}

# Defaults kept from the original loader (load_wgs84_points_to_waypoints, "Phase A" metadata).
DEFAULT_DELTA_Z_M = 0.3
DEFAULT_HOLD_S = 1.0

MAX_DEPTH_M = 30.0  # config_pkg/constants.py MAX_DEPTH
MAX_HOLD_S = 3600.0
MAX_WAYPOINTS = 500

# A datum closer than this to the one already used is treated as the same datum (no re-transform).
DATUM_SAME_TOL_M = 0.01

Datum = Tuple[float, float, float]  # (lat deg, lon deg, alt m HAE)


@dataclass(frozen=True)
class WaypointDef:
    """One waypoint as written in the mission file."""

    lat: float
    lon: float
    alt: Optional[float]  # HAE metres, None if the row has no alt
    depth: Optional[float]  # metres below the surface (positive), None if the row has no depth
    action: int = ACTION_PASS
    hold_s: float = 0.0
    rise_cap_m: float = 0.0
    line: int = 0  # 1-based line in the file (for messages)


@dataclass(frozen=True)
class MissionDef:
    name: str
    source: str
    waypoints: Tuple[WaypointDef, ...]


class MissionFormatError(ValueError):
    """The mission file cannot be used; the message names the line."""


# ---------------------------------------------------------------------------- parsing

_TRUE = ('1', 'true', 'yes', 'y', 'on')


def _float(raw: str, what: str, line: int) -> float:
    try:
        v = float(raw)
    except ValueError:
        raise MissionFormatError(f'line {line}: {what} {raw!r} is not a number') from None
    if not math.isfinite(v):
        raise MissionFormatError(f'line {line}: {what} must be finite, got {raw!r}')
    return v


def _opt_float(raw: str, what: str, line: int) -> Optional[float]:
    raw = (raw or '').strip()
    return None if not raw else _float(raw, what, line)


def parse_mission_csv(text: str, *, name: str = '', source: str = '') -> MissionDef:
    """Parse mission CSV text. Raises MissionFormatError naming the offending line."""
    reader = csv.DictReader(io.StringIO(text))
    if not reader.fieldnames:
        raise MissionFormatError('missing CSV header row')
    fields = {(h or '').strip().lower() for h in reader.fieldnames}
    if not {'lat', 'lon'} <= fields or not ({'alt', 'depth'} & fields):
        raise MissionFormatError(
            f'header must have lat, lon and alt and/or depth; got {reader.fieldnames!r}'
        )

    waypoints: List[WaypointDef] = []
    for row in reader:
        line = reader.line_num
        cells = {
            (k or '').strip().lower(): (v or '').strip()
            for k, v in row.items()
            if k is not None and isinstance(v, str)
        }
        if not any(cells.values()):
            continue
        lat_raw = cells.get('lat', '')
        if lat_raw.startswith('#'):
            continue
        lat = _float(lat_raw, 'lat', line)
        lon = _float(cells.get('lon', ''), 'lon', line)
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise MissionFormatError(f'line {line}: lat/lon out of range ({lat}, {lon})')
        alt = _opt_float(cells.get('alt', ''), 'alt', line)
        depth = _opt_float(cells.get('depth', ''), 'depth', line)
        if alt is None and depth is None:
            raise MissionFormatError(f'line {line}: needs alt or depth')
        if depth is not None:
            depth = abs(depth)
            if depth > MAX_DEPTH_M:
                raise MissionFormatError(f'line {line}: depth {depth} m exceeds {MAX_DEPTH_M} m')

        hold = _opt_float(cells.get('hold_s', ''), 'hold_s', line)
        dz = _opt_float(cells.get('delta_z_m', ''), 'delta_z_m', line)
        if hold is not None and not 0.0 <= hold <= MAX_HOLD_S:
            raise MissionFormatError(
                f'line {line}: hold_s must be 0..{MAX_HOLD_S:.0f}, got {hold}'
            )
        if dz is not None and dz < 0.0:
            raise MissionFormatError(f'line {line}: delta_z_m must be >= 0, got {dz}')

        action_raw = cells.get('action', '').lower()
        if action_raw:
            if action_raw not in ACTION_BY_NAME:
                raise MissionFormatError(
                    f'line {line}: action {action_raw!r} is not one of pass, wait, surface'
                )
            action = ACTION_BY_NAME[action_raw]
        else:
            up_down = (cells.get('up_down', '') or cells.get('vertical_bump', '')).lower()
            if up_down in _TRUE:
                action = ACTION_SURFACE
                if dz is None:
                    dz = DEFAULT_DELTA_Z_M
            elif hold is not None:
                action = ACTION_WAIT
            else:
                action = ACTION_PASS

        if action == ACTION_WAIT:
            if hold is None:
                raise MissionFormatError(f'line {line}: action wait needs hold_s')
            hold_s, rise = hold, 0.0
        elif action == ACTION_SURFACE:
            hold_s = DEFAULT_HOLD_S if hold is None else hold
            rise = dz if dz is not None else (depth if depth is not None else DEFAULT_DELTA_Z_M)
        else:
            hold_s, rise = 0.0, 0.0

        waypoints.append(
            WaypointDef(
                lat=lat,
                lon=lon,
                alt=alt,
                depth=depth,
                action=action,
                hold_s=float(hold_s),
                rise_cap_m=float(rise),
                line=line,
            )
        )
        if len(waypoints) > MAX_WAYPOINTS:
            raise MissionFormatError(f'more than {MAX_WAYPOINTS} waypoints')

    if not waypoints:
        raise MissionFormatError('no waypoints in the file')
    return MissionDef(name=name, source=source, waypoints=tuple(waypoints))


def parse_captured_waypoint(text: str, *, name: str = '', source: str = '') -> MissionDef:
    """A single waypoint saved by capture_waypoint (JSON with lat, lon and map z) as a 1-waypoint
    mission: depth = -z (map z is the pressure depth), action pass."""
    try:
        d = json.loads(text)
        lat, lon = float(d['lat']), float(d['lon'])
        z = float(d.get('z', 0.0))
    except (ValueError, KeyError, TypeError) as exc:
        raise MissionFormatError(f'not a capture_waypoint file: {exc}') from None
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise MissionFormatError(f'lat/lon out of range ({lat}, {lon})')
    wp = WaypointDef(lat=lat, lon=lon, alt=None, depth=max(0.0, -z), line=1)
    return MissionDef(name=name, source=source, waypoints=(wp,))


def read_mission_file(path: str | Path) -> MissionDef:
    """Mission CSV, or a capture_waypoint .json (one waypoint)."""
    p = Path(path)
    try:
        text = p.read_text(encoding='utf-8')
    except OSError as exc:
        raise MissionFormatError(f'cannot read {p}: {exc.strerror or exc}') from None
    if p.suffix.lower() == '.json':
        return parse_captured_waypoint(text, name=p.stem, source=str(p))
    return parse_mission_csv(text, name=p.stem, source=str(p))


# ---------------------------------------------------------------------------- WGS84 -> ENU
# sources:
# https://gssc.esa.int/navipedia/index.php?title=Ellipsoidal_and_Cartesian_Coordinates_Conversion
# https://gssc.esa.int/navipedia/index.php/Transformations_between_ECEF_and_ENU_coordinates


def degrees_to_radians(lat: float, lon: float) -> tuple:
    return math.radians(lat), math.radians(lon)


def wgs84_to_ecef(lat_rad: float, lon_rad: float, alt_m: float) -> tuple:
    """Geodetic (radians, metres) to ECEF (m)."""
    a = 6378137.0
    f = 1.0 / 298.257223563
    e_sq = 2.0 * f - f**2
    n = a / math.sqrt(1.0 - e_sq * math.sin(lat_rad) ** 2)
    x = (n + alt_m) * math.cos(lat_rad) * math.cos(lon_rad)
    y = (n + alt_m) * math.cos(lat_rad) * math.sin(lon_rad)
    z = ((1.0 - e_sq) * n + alt_m) * math.sin(lat_rad)
    return x, y, z


def diff_ecef_to_enu(lat0_rad: float, lon0_rad: float, dx: float, dy: float, dz: float) -> tuple:
    """ECEF delta (dx, dy, dz) to ENU at origin (lat0, lon0 in radians)."""
    sin_lat, cos_lat = math.sin(lat0_rad), math.cos(lat0_rad)
    sin_lon, cos_lon = math.sin(lon0_rad), math.cos(lon0_rad)
    east = -sin_lon * dx + cos_lon * dy
    north = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz
    up = cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz
    return east, north, up


def waypoints_to_enu(
    waypoints: Sequence[WaypointDef], datum: Datum
) -> List[Tuple[float, float, float]]:
    """Map-frame (east, north, up) of each waypoint, origin = datum.

    Horizontal position uses the row's alt if given, else the datum height. z = -depth for
    depth rows (map z is the pressure depth), else alt relative to the datum.
    """
    lat0, lon0, alt0 = datum
    lat0_rad, lon0_rad = degrees_to_radians(lat0, lon0)
    x0, y0, z0 = wgs84_to_ecef(lat0_rad, lon0_rad, alt0)
    out = []
    for wp in waypoints:
        alt = wp.alt if wp.alt is not None else alt0
        x, y, z = wgs84_to_ecef(*degrees_to_radians(wp.lat, wp.lon), alt)
        e, n, u = diff_ecef_to_enu(lat0_rad, lon0_rad, x - x0, y - y0, z - z0)
        if wp.depth is not None:
            u = -wp.depth
        out.append((e, n, u))
    return out


# ---------------------------------------------------------------------------- datum


def datum_shift_m(
    lat0: float, lon0: float, alt0: float, lat1: float, lon1: float, alt1: float
) -> tuple:
    """(horizontal, vertical) distance in metres between two datums.

    Local flat earth; exact enough for
    the metre-scale shifts between re-locks)."""
    north = math.radians(lat1 - lat0) * 6378137.0
    east = math.radians(lon1 - lon0) * 6378137.0 * math.cos(math.radians(0.5 * (lat0 + lat1)))
    return math.hypot(north, east), abs(alt1 - alt0)


def datum_changed(prev: Optional[Datum], new: Datum, tol_m: float = DATUM_SAME_TOL_M) -> bool:
    """True if ``new`` must trigger a (re-)transform: no previous datum, or it moved > tol_m."""
    if prev is None:
        return True
    h, v = datum_shift_m(*prev, *new)
    return h > tol_m or v > tol_m


# ---------------------------------------------------------------------------- files

_NAME_BAD = re.compile(r'[^A-Za-z0-9_-]+')


def sanitize_name(name: str) -> str:
    """Safe file stem: letters, digits, '-' and '_'; other runs become '_'. Never empty, max 64."""
    stem = name.strip()
    if stem.lower().endswith('.csv'):
        stem = stem[:-4]
    s = _NAME_BAD.sub('_', stem).strip('_')[:64]
    return s or 'mission'


def write_atomic(path: str | Path, text: str) -> Path:
    """Write text so readers never see a half-written file.

    Temp file + rename in the same folder.
    """
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f'.{p.name}.', dir=str(p.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8', newline='') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, p)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    return p


def resolve_mission_path(path: str, search_dirs: Iterable[str | Path]) -> Path:
    """Find a mission file.

    An existing path, or a file name (with or without .csv) in one of search_dirs.
    """
    p = Path(os.path.expanduser(path))
    if p.is_file():
        return p
    names = [p.name] if p.suffix.lower() == '.csv' else [p.name, p.name + '.csv']
    for d in search_dirs:
        for n in names:
            cand = Path(os.path.expanduser(str(d))) / n
            if cand.is_file():
                return cand
    raise MissionFormatError(f'mission file not found: {path}')


# ---------------------------------------------------------------------------- catalog


@dataclass
class CatalogEntry:
    """One mission file the vehicle could load (see custom_msgs/MissionCatalogEntry)."""

    name: str
    file: str
    path: str
    source: str  # 'builtin' or 'uploaded'
    mission: Optional[MissionDef]  # None when the file does not parse
    error: str = ''


def scan_missions(dirs: Iterable[tuple]) -> list:
    """
    List the mission files in (directory, source) pairs, sorted by source then name.

    Every *.csv is listed, a broken one with its error so the operator sees why it can't be
    loaded. A *.json is listed only if it is a capture_waypoint file: the missions folder also
    holds other JSON (e.g. default_mission_origin.json) that is not a mission.
    The first directory wins when the same file name exists in several (like resolve_mission_path).
    """
    seen = set()
    out = []
    for d, source in dirs:
        base = Path(os.path.expanduser(str(d)))
        if not base.is_dir():
            continue
        for p in sorted(base.iterdir()):
            ext = p.suffix.lower()
            if not p.is_file() or ext not in ('.csv', '.json') or p.name in seen:
                continue
            if ext == '.json' and not _is_capture_file(p):
                continue
            try:
                mission = read_mission_file(p)
                err = ''
            except MissionFormatError as exc:
                if ext == '.json':
                    continue
                mission, err = None, str(exc)
            seen.add(p.name)
            out.append(CatalogEntry(name=p.stem, file=p.name, path=str(p), source=source,
                                    mission=mission, error=err))
    order = {'builtin': 0, 'uploaded': 1}
    out.sort(key=lambda e: (order.get(e.source, 2), e.name.lower()))
    return out


def _is_capture_file(path: Path) -> bool:
    """capture_waypoint JSON (has frame_id + map z), not e.g. default_mission_origin.json."""
    try:
        d = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return False
    return isinstance(d, dict) and 'z' in d and 'frame_id' in d


def catalog_signature(dirs: Iterable[tuple]) -> tuple:
    """Cheap change detector: (path, mtime, size) of every candidate file."""
    sig = []
    for d, _ in dirs:
        base = Path(os.path.expanduser(str(d)))
        if not base.is_dir():
            continue
        for p in base.iterdir():
            if p.is_file() and p.suffix.lower() in ('.csv', '.json'):
                st = p.stat()
                sig.append((str(p), st.st_mtime_ns, st.st_size))
    return tuple(sorted(sig))
