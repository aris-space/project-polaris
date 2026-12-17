# Changelog

## 1.11.0

- **Trail as points**: every stored fix is a dot joined by a thin line (like the Foxglove Map
  panel), so jumps between fixes are visible instead of being drawn as a smooth path. Setting
  *Trail*: points + line (default), points only, line only. Dots are drawn on one canvas, so long
  trails stay fast.
- **Heading from odometry**: each source has a *Heading topic* (default
  `/odometry/filtered/global`; Odometry, Pose(WithCovariance)Stamped, Imu or PoseInFrame, ENU). The
  arrow shows the real orientation; it is no longer derived from the path, so a position jump
  doesn't turn it. No heading for 3 s -> plain dot.

## 1.10.0

- **Several localisation sources** on the map to compare topics (e.g. EKF vs RTK vs SBL): each has
  its own topic, label, colour, marker and trail; add up to 6, hide, remove, or make one primary.
- The **primary** source (★, first visible) drives Follow, Center on vehicle and the first
  auto-zoom; secondary markers are drawn slightly smaller.
- **Legend** (with 2+ sources): last-fix age per source and distance to the primary; click a row to
  hide/show it.
- Older layouts migrate: their vehicle topic and colour become the first source.

## 1.9.0

- **Send to vehicle**: uploads the mission as a CSV to `mission_manager`
  (`/mission_manager/upload`). The vehicle validates it, saves it and makes it the loaded
  mission with no node restarts. The answer appears as a toast; a refusal (e.g. a mission is
  running) is shown verbatim; the request times out after 8 s.
- **Export CSV**: the same CSV as a file (`lat,lon,depth,action,hold_s,delta_z_m`).
- Mission menu **Vehicle** section: shows the mission loaded on the vehicle (`/mission/active`),
  and the chip shows "✓ vehicle" when that is exactly this mission.
- Warns before sending a path that leaves the safe area. Survey missions can't be sent yet.

## 1.8.0

- **Go to test site**: pin button on the right (under fit / vehicle / follow) with Goldbach (Lake Zurich,
  steg / SBL line), Pool IPZ and Lake St. Moritz; the map flies there to plan a test or mission.
  Works in Plan and Watch mode; turns Follow vehicle off. Sites live in `src/sites.ts`.

## 1.7.0

- Every waypoint has its own **depth** (m below the surface, 0–30 m, 0.1 m resolution)
- **Standard depth** (per mission, default 1.5 m) in the tool palette and the sidebar settings:
  every new waypoint takes it; changing it does not touch existing waypoints
- Waypoint card: Depth row (−/+ 0.5 m or typed, comma decimals ok), "↺ standard" reset,
  "Apply to all: depth / action"
- Depth pill under each waypoint on the map (highlighted when it differs from the standard);
  status bar and mission list show the depth / depth range
- Depth survives drag, action changes (Pass no longer drops fields), undo, save, export/import;
  older missions and files get the standard depth on load
- Keyboard shortcuts keep working after the waypoint card is closed (focus returns to the panel)

## 1.6.0

- Waypoint actions: **Pass** (no stopping, default), **Stop & wait** (hold time) and
  **Surface** (rise to the surface / ice, optional hold at the top)
- Click a waypoint to open its card: pick the action, set the time (± 5 s or type it),
  "Apply to all waypoints", Delete
- Map badges on waypoints (⏸ 30s / ⤒ 10s); status bar counts waits / surfaces
- Actions survive drag, undo, save, export/import (`path[i].action`, `path[i].holdS`)

## 1.5.1

- Survey area edges show their length (violet labels), also while drawing
- Live length label on the segment being drawn (safe area, survey area and path)
- Path and survey area both stay visible and editable when switching between Waypoints and Survey;
  the type switch only selects the drawing tool. Status bar and mission list show both.

## 1.5.0

- Mission type switch in Plan mode: **Waypoints** (path planner) or **Survey**
- Survey: draw the area to be surveyed like the safe area (≥ 3 vertices, close on first vertex /
  Enter / double-click), violet fill; drag / "+" insert / select + Delete / right-click to edit
- Survey area size in the status bar; warning (red dashed outline) when it reaches outside the safe area
- Switching type keeps both the path and the survey area (undoable); key `4` toggles the type
- Mission files and saved missions carry `type`, `survey`, `surveyClosed` (older files load as waypoints)

## 1.4.0

- Export / import missions as JSON files (independent of the Foxglove layout, e.g. for git):
  Export current, per-mission export, Export all (library file), Import… (multiple files,
  validation, duplicate names get " (2)", a single imported mission opens right away)
- Plan / Watch modes: Watch is view only (editing tools hidden, points locked, map clicks and
  edit shortcuts ignored) but you can still switch between saved missions and export
- Mode is also available in the panel settings and saved with the layout

## 1.3.0

- Saved missions: mission chip at the top of the map with name field, Save (⌘/Ctrl S),
  Save as copy, New mission, and a list of saved missions to switch between or delete
- Unsaved-changes indicator; loading another mission or starting a new one asks for
  confirmation when there are unsaved changes; loading is undoable
- Saved missions are stored in the panel's layout state

## 1.2.0

- Vehicle trail history: new "All points" mode (default) keeps the whole trail; "Last N points" still available
- Min. point spacing (default 0.2 m) so GNSS jitter while stationary doesn't pile up trail points
- "Clear trail" action in the Vehicle position settings
- Follow vehicle no longer re-centres on every fix: it centres once, then only when the vehicle leaves the middle half of the view (map and planned path stop shaking)
- Heading arrow only updates after >= 1.5 m of real movement (no twitching while stationary)
- Trail is appended incrementally (scales to long missions); eslint ignores dist/

## 1.1.0

- Click a point (safe-area vertex, waypoint or start) to select it, then press Delete/Backspace to remove it; Esc deselects
- Path tool snaps to the start: clicking on or near START (with ≥ 2 waypoints) closes the loop and finishes the path

## 1.0.0

- Initial mission planner panel (frontend only, mission stored in the layout):
  - Safe-area polygon (≥ 3 vertices) with translucent red outside mask; drag / insert / delete vertices
  - Start point via map click (cross) or current GNSS fix
  - Click-to-add path from the start point with segment lengths, close-loop toggle, safe-area violation highlighting
  - Vehicle position + trail (last N points) from a NavSatFix / LocationFix topic, follow mode
  - Street / satellite / custom tile basemaps, light & dark theme, undo/redo, keyboard shortcuts
