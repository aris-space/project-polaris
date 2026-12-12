/**
 * Known test sites for "Go to test site". Coordinates come from the autonomy stack:
 * - Goldbach: SBL line anchor at the steg (pier) tip, see
 *   src/autonomy/autonomy_bringup_pkg/missions/sbl_line_goldbach*.csv; the view is
 *   nudged lakeward so the steg and the SBL line (up to ~50 m out) are both visible.
 * - Pool IPZ: src/autonomy/autonomy_bringup_pkg/missions/pool_mission.csv.
 * - Lake St. Moritz: sim / default mission origin (ice hole near the east shore),
 *   src/autonomy/autonomy_bringup_pkg/missions/default_mission_origin.json; the view is
 *   centred on the lake (west of that origin) so the whole lake is in view.
 * Add a site by appending an entry here.
 */
export type TestSite = {
  id: string;
  name: string;
  /** Second line in the menu. */
  place: string;
  lat: number;
  lon: number;
  zoom: number;
};

export const TEST_SITES: TestSite[] = [
  {
    id: "goldbach",
    name: "Goldbach",
    place: "Lake Zurich · steg / SBL line",
    lat: 47.32886,
    lon: 8.57245,
    zoom: 19,
  },
  {
    id: "pool-ipz",
    name: "Pool IPZ",
    place: "Innovation Park Zurich · pool",
    lat: 47.404964,
    lon: 8.63165,
    zoom: 19,
  },
  {
    id: "st-moritz",
    name: "Lake St. Moritz",
    place: "Engadin · ice tests",
    // Lake centre (~700 m west of the sim origin at the east-shore ice hole,
    // 46.494536 / 9.856195) so the whole lake is in view.
    lat: 46.4942,
    lon: 9.847,
    zoom: 16,
  },
];
