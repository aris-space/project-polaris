import {
  PanelExtensionContext,
  SettingsTreeAction,
  Time,
  Topic,
} from "@foxglove/extension";
import {
  KeyboardEvent,
  ReactElement,
  useCallback,
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import { createRoot } from "react-dom/client";

import "./styles.css";
import { analyzeMission, distanceM } from "./geo";
import { HandleKind, MapCallbacks, MapController, Selection } from "./map/MapController";
import { extractFix, extractHeadingDeg } from "./messages";
import { csvProblems, missionToCsv, vehicleMissionName } from "./missionCsv";
import {
  ImportedMission,
  libraryToFile,
  missionToFile,
  normalizeMission,
  parseMissionFile,
  saveTextFile,
  slugify,
  uniqueName,
} from "./missionFile";
import { buildSettingsNodes } from "./settings";
import {
  Config,
  DEFAULT_CONFIG,
  EMPTY_MISSION,
  Fix,
  LatLon,
  Mission,
  MissionType,
  Waypoint,
  WaypointAction,
  clampDepth,
  formatDepth,
  PolygonKind,
  MAX_SOURCES,
  PositionSource,
  SOURCE_COLORS,
  SavedMission,
  Tool,
} from "./types";
import { MissionMenu, UNTITLED , VehicleMission } from "./ui/MissionMenu";
import { SitesMenu } from "./ui/SitesMenu";
import { LegendRow, SourcesLegend } from "./ui/SourcesLegend";
import { StatusBar } from "./ui/StatusBar";
import { ClearTarget, Toolbar, gnssUsable } from "./ui/Toolbar";
import { WaypointInspector } from "./ui/WaypointInspector";
import { IconFit, IconFollow, IconVehicle } from "./ui/icons";

const UNDO_LIMIT = 50;

/** mission_manager's active mission (custom_msgs/Mission, latched) and its upload service. */
const VEHICLE_MISSION_TOPIC = "/mission/active";
const UPLOAD_SERVICE = "/mission_manager/upload";
const SERVICE_TIMEOUT_MS = 8000;

function parseVehicleMission(msg: unknown): VehicleMission | undefined {
  if (msg == undefined || typeof msg !== "object") {
    return undefined;
  }
  const m = msg as { name?: unknown; id?: unknown; transformed?: unknown; waypoints?: unknown };
  if (typeof m.name !== "string") {
    return undefined;
  }
  return {
    name: m.name,
    id: typeof m.id === "string" ? m.id : "",
    waypoints: Array.isArray(m.waypoints) ? m.waypoints.length : 0,
    transformed: m.transformed === true,
    receivedAt: Date.now(),
  };
}

/** Display name of a source: its label, else its topic. */
function sourceName(s: PositionSource | undefined): string {
  if (!s) {
    return "vehicle";
  }
  return s.label !== "" ? s.label : s.topic !== "" ? s.topic : "new source";
}

type SourceTrack = { topic: string; track: LatLon[]; head?: LatLon; lastAt?: number };
/** Latest orientation of a source from its heading topic (compass deg) and when it arrived. */
type SourceHeading = { topic: string; deg: number; at: number };

/** A heading older than this (vs. the current time) is not drawn: the marker becomes a dot. */
const HEADING_STALE_MS = 3000;

/** heading topic -> ids of the sources using it. */
function headingTopicToSourceIds(sources: PositionSource[]): Map<string, string[]> {
  const m = new Map<string, string[]>();
  for (const s of sources) {
    if (s.headingTopic) {
      m.set(s.headingTopic, [...(m.get(s.headingTopic) ?? []), s.id]);
    }
  }
  return m;
}

/** topic -> ids of the sources showing it (two sources may use the same topic). */
function topicToSourceIds(sources: PositionSource[]): Map<string, string[]> {
  const m = new Map<string, string[]>();
  for (const s of sources) {
    if (s.topic) {
      m.set(s.topic, [...(m.get(s.topic) ?? []), s.id]);
    }
  }
  return m;
}

/** CSV without its timestamp comment, to compare missions independent of when they were made. */
const csvContent = (name: string, m: Mission) => missionToCsv(name, m, new Date(0));
/** Safety cap for "All points" trail history. */
const TRAIL_CAP = 200_000;

function toMillis(t: Time | undefined): number | undefined {
  return t == undefined ? undefined : t.sec * 1000 + t.nsec / 1e6;
}

/** Merge persisted layout state with defaults, defensively. */
function loadConfig(initial: unknown): Config {
  const saved = (initial ?? {}) as Partial<Config>;
  const missions: SavedMission[] = Array.isArray(saved.missions)
    ? saved.missions
        .filter((m) => typeof m.id === "string" && typeof m.name === "string")
        .map((m) => ({
          id: m.id,
          name: m.name,
          mission: normalizeMission(m.mission),
          savedAt: Number.isFinite(m.savedAt) ? m.savedAt : 0,
        }))
    : [];
  const activeMissionId =
    typeof saved.activeMissionId === "string" && missions.some((m) => m.id === saved.activeMissionId)
      ? saved.activeMissionId
      : null;
  return {
    ...DEFAULT_CONFIG,
    ...saved,
    sources: loadSources(saved),
    trailStyle: saved.trailStyle === "points" || saved.trailStyle === "line" ? saved.trailStyle : "points+line",
    mode: saved.mode === "watch" ? "watch" : "plan",
    mission: normalizeMission(saved.mission),
    missionName: typeof saved.missionName === "string" ? saved.missionName : "",
    activeMissionId,
    missions,
  };
}

/** Sources from the layout; layouts from before 1.10 had one vehicleTopic / vehicleColor. */
function loadSources(saved: Partial<Config> & { vehicleTopic?: unknown; vehicleColor?: unknown }) {
  if (Array.isArray(saved.sources)) {
    const list = saved.sources
      .filter((s): s is PositionSource => typeof s === "object" && typeof s.topic === "string")
      .slice(0, MAX_SOURCES)
      .map((s, i) => ({
        id: typeof s.id === "string" && s.id ? s.id : `src-${i + 1}`,
        topic: s.topic,
        label: typeof s.label === "string" ? s.label : "",
        color: typeof s.color === "string" && s.color ? s.color : SOURCE_COLORS[i % SOURCE_COLORS.length]!,
        // Layouts may lack the field: anything but an explicit false is visible.
        visible: (s.visible as unknown) !== false,
        headingTopic: typeof s.headingTopic === "string" ? s.headingTopic : "",
      }));
    if (list.length > 0) {
      return list;
    }
  }
  const legacy = DEFAULT_CONFIG.sources[0]!;
  return [
    {
      ...legacy,
      topic: typeof saved.vehicleTopic === "string" ? saved.vehicleTopic : legacy.topic,
      headingTopic:
        typeof saved.vehicleTopic !== "string" || saved.vehicleTopic === legacy.topic ? legacy.headingTopic : "",
      color: typeof saved.vehicleColor === "string" && saved.vehicleColor ? saved.vehicleColor : legacy.color,
    },
  ];
}

function sameMission(a: Mission, b: Mission): boolean {
  return JSON.stringify(a) === JSON.stringify(b);
}

function isEmptyMission(m: Mission): boolean {
  return m.safeArea.length === 0 && m.start == undefined && m.path.length === 0;
}

function newMissionId(): string {
  return `m-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 7)}`;
}

/** Drop consecutive points closer than 5 cm (double-click artefacts). */
function dedupe<T extends LatLon>(points: T[]): T[] {
  return points.filter((p, i) => i === 0 || distanceM(points[i - 1]!, p) > 0.05);
}

/** Same waypoint with a new action; "pass" drops the action fields but keeps position and depth. */
function withAction(w: Waypoint, action: WaypointAction, holdS: number): Waypoint {
  if (action === "pass") {
    return { lat: w.lat, lon: w.lon, depthM: w.depthM };
  }
  return { ...w, action, holdS };
}

function MissionPlannerPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  // ------------------------------------------------------------------ config / mission state
  const [config, setConfig] = useState<Config>(() => loadConfig(context.initialState));
  const updateConfig = useCallback(
    (patch: Partial<Config>) => {
      setConfig((prev) => {
        const next = { ...prev, ...patch };
        context.saveState(next);
        return next;
      });
    },
    [context],
  );

  const configRef = useRef(config);
  configRef.current = config;
  const mission = config.mission;
  const missionRef = useRef(mission);
  missionRef.current = mission;
  const [selection, setSelection] = useState<Selection>();
  const past = useRef<Mission[]>([]);
  const future = useRef<Mission[]>([]);

  const commit = useCallback(
    (next: Mission) => {
      past.current.push(missionRef.current);
      if (past.current.length > UNDO_LIMIT) {
        past.current.shift();
      }
      future.current = [];
      missionRef.current = next;
      updateConfig({ mission: next });
    },
    [updateConfig],
  );

  const undo = useCallback(() => {
    const prev = past.current.pop();
    if (!prev) {
      return;
    }
    future.current.push(missionRef.current);
    setSelection(undefined);
    missionRef.current = prev;
    updateConfig({ mission: prev });
  }, [updateConfig]);

  const redo = useCallback(() => {
    const next = future.current.pop();
    if (!next) {
      return;
    }
    past.current.push(missionRef.current);
    setSelection(undefined);
    missionRef.current = next;
    updateConfig({ mission: next });
  }, [updateConfig]);

  const [tool, setTool] = useState<Tool>("pan");
  const [cursor, setCursor] = useState<LatLon | undefined>();

  // ------------------------------------------------------------------ Foxglove render loop
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const [colorScheme, setColorScheme] = useState<"dark" | "light">("dark");
  const [topics, setTopics] = useState<readonly Topic[]>([]);
  const [now, setNow] = useState(() => Date.now());
  const [gnssFix, setGnssFix] = useState<Fix | undefined>();
  /**
   * Per localisation source (by source id): stored trail points (thinned by min spacing, capped by
   * the history setting), the latest raw position (marker) and when it arrived.
   */
  const tracksRef = useRef<Map<string, SourceTrack>>(new Map());
  const headingsRef = useRef<Map<string, SourceHeading>>(new Map());
  const [trackVersion, setTrackVersion] = useState(0);

  const liveValue = {
    byTopic: topicToSourceIds(config.sources),
    byHeadingTopic: headingTopicToSourceIds(config.sources),
    gnss: config.gnssTopic,
    keep: config.vehicleHistoryMode === "all" ? TRAIL_CAP : Math.max(0, config.vehicleHistory),
    minSpacing: Math.max(0, config.vehicleMinSpacing),
  };
  const live = useRef(liveValue);
  live.current = liveValue;

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      setRenderDone(() => done);
      if (renderState.colorScheme) {
        setColorScheme(renderState.colorScheme);
      }
      if (renderState.topics) {
        setTopics(renderState.topics);
      }
      const nowMs = toMillis(renderState.currentTime) ?? Date.now();
      setNow(nowMs);

      if (renderState.didSeek === true) {
        for (const t of tracksRef.current.values()) {
          t.track = [];
          t.head = undefined;
          t.lastAt = undefined;
        }
        headingsRef.current.clear();
        setTrackVersion((v) => v + 1);
        setGnssFix(undefined);
      }

      const frame = renderState.currentFrame;
      if (!frame || frame.length === 0) {
        return;
      }
      const { byTopic, byHeadingTopic, gnss, keep, minSpacing } = live.current;
      let trackChanged = false;
      let latestGnss: Fix | undefined;
      for (const ev of frame) {
        const at = toMillis(ev.receiveTime) ?? nowMs;
        const ids = byTopic.get(ev.topic);
        if (ids) {
          const fix = extractFix(ev.message, at);
          if (fix && (fix.status == undefined || fix.status >= 0)) {
            const p = { lat: fix.lat, lon: fix.lon };
            for (const id of ids) {
              let t = tracksRef.current.get(id);
              if (!t) {
                t = { topic: ev.topic, track: [] };
                tracksRef.current.set(id, t);
              }
              t.lastAt = at;
              if (t.head?.lat !== p.lat || t.head.lon !== p.lon) {
                t.head = p;
                trackChanged = true;
                const last = t.track[t.track.length - 1];
                if (keep > 0 && (!last || distanceM(last, p) >= Math.max(minSpacing, 1e-6))) {
                  t.track.push(p);
                  if (t.track.length > keep) {
                    t.track.splice(0, t.track.length - keep);
                  }
                }
              }
            }
          }
        }
        const headingIds = byHeadingTopic.get(ev.topic);
        if (headingIds) {
          const deg = extractHeadingDeg(ev.message);
          if (deg != undefined) {
            for (const id of headingIds) {
              const prev = headingsRef.current.get(id);
              headingsRef.current.set(id, { topic: ev.topic, deg, at });
              // Redraw on a visible change only (odometry runs at 20-50 Hz).
              if (!prev || Math.abs(prev.deg - deg) >= 0.5 || prev.topic !== ev.topic) {
                trackChanged = true;
              }
            }
          }
        }
        if (ev.topic === gnss) {
          latestGnss = extractFix(ev.message, at) ?? latestGnss;
        }
        if (ev.topic === VEHICLE_MISSION_TOPIC) {
          const vm = parseVehicleMission(ev.message);
          if (vm) {
            setVehicleMission(vm);
          }
        }
      }
      if (trackChanged) {
        setTrackVersion((v) => v + 1);
      }
      if (latestGnss) {
        setGnssFix(latestGnss);
      }
    };
    context.watch("currentFrame");
    context.watch("currentTime");
    context.watch("topics");
    context.watch("colorScheme");
    context.watch("didSeek");
    context.setDefaultPanelTitle("Mission Planner");
  }, [context]);

  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  const sourceTopicsKey = config.sources.map((s) => `${s.id}=${s.topic}>${s.headingTopic}`).join("|");
  useEffect(() => {
    const subs = [
      ...new Set(
        [
          ...config.sources.flatMap((s) => [s.topic, s.headingTopic]),
          config.gnssTopic,
          VEHICLE_MISSION_TOPIC,
        ].filter(
          (t) => t.length > 0,
        ),
      ),
    ];
    context.subscribe(subs.map((topic) => ({ topic })));
    for (const [id, h] of headingsRef.current) {
      if (config.sources.find((x) => x.id === id)?.headingTopic !== h.topic) {
        headingsRef.current.delete(id);
      }
    }
    // Reset a source's trail when its topic changes; drop removed sources.
    const keepIds = new Set(config.sources.map((s) => s.id));
    for (const [id, t] of tracksRef.current) {
      const src = config.sources.find((s) => s.id === id);
      if (!keepIds.has(id) || src?.topic !== t.topic) {
        tracksRef.current.delete(id);
      }
    }
    setTrackVersion((v) => v + 1);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [context, sourceTopicsKey, config.gnssTopic]);

  // Shrinking the history applies immediately.
  useEffect(() => {
    const keep = live.current.keep;
    let changed = false;
    for (const t of tracksRef.current.values()) {
      if (t.track.length > keep) {
        t.track.splice(0, t.track.length - keep);
        changed = true;
      }
    }
    if (changed) {
      setTrackVersion((v) => v + 1);
    }
  }, [config.vehicleHistoryMode, config.vehicleHistory]);

  useEffect(() => {
    setGnssFix(undefined);
  }, [config.gnssTopic]);

  // ------------------------------------------------------------------ mission editing
  const finishDrawing = useCallback(() => {
    const m = missionRef.current;
    if (tool === "safe" && !m.safeClosed) {
      const safeArea = dedupe(m.safeArea);
      if (safeArea.length >= 3) {
        commit({ ...m, safeArea, safeClosed: true });
        setTool(m.start ? "pan" : "start");
      }
      return;
    }
    if (tool === "survey" && !m.surveyClosed) {
      const survey = dedupe(m.survey);
      if (survey.length >= 3) {
        commit({ ...m, survey, surveyClosed: true });
        setTool("pan");
      }
      return;
    }
    if (tool === "path") {
      const path = dedupe(m.path);
      if (path.length !== m.path.length) {
        commit({ ...m, path });
      }
    }
    setTool("pan");
  }, [tool, commit]);

  const removeLastPoint = useCallback(() => {
    const m = missionRef.current;
    if (tool === "safe" && !m.safeClosed && m.safeArea.length > 0) {
      commit({ ...m, safeArea: m.safeArea.slice(0, -1) });
    } else if (tool === "survey" && !m.surveyClosed && m.survey.length > 0) {
      commit({ ...m, survey: m.survey.slice(0, -1) });
    } else if (tool === "path" && m.path.length > 0) {
      const path = m.path.slice(0, -1);
      commit({ ...m, path, closed: m.closed && path.length >= 2 });
    }
  }, [tool, commit]);

  const setStart = useCallback(
    (p: LatLon) => {
      const m = missionRef.current;
      commit({ ...m, start: p });
      if (m.type === "survey") {
        setTool(m.survey.length === 0 ? "survey" : "pan");
      } else {
        setTool(m.path.length === 0 ? "path" : "pan");
      }
    },
    [commit],
  );

  const toggleLoop = useCallback(() => {
    const m = missionRef.current;
    if (m.type === "waypoints" && m.start && m.path.length >= 2) {
      commit({ ...m, closed: !m.closed });
    }
  }, [commit]);

  const startFromGnss = useCallback(() => {
    if (gnssFix && gnssUsable(gnssFix, now)) {
      const p = { lat: gnssFix.lat, lon: gnssFix.lon };
      setStart(p);
      mapRef.current?.centerOn(p);
    }
  }, [gnssFix, now, setStart]);

  /** Delete one point. Returns false if not allowed (closed safe area needs >= 3 vertices). */
  const deletePoint = useCallback(
    (kind: HandleKind, index: number): boolean => {
      const m = missionRef.current;
      if (kind === "start") {
        commit({ ...m, start: null });
        if (tool === "path") {
          setTool("pan");
        }
      } else if (kind === "safe") {
        if (m.safeClosed && m.safeArea.length <= 3) {
          return false;
        }
        commit({ ...m, safeArea: m.safeArea.filter((_, i) => i !== index) });
      } else if (kind === "survey") {
        if (m.surveyClosed && m.survey.length <= 3) {
          return false;
        }
        commit({ ...m, survey: m.survey.filter((_, i) => i !== index) });
      } else {
        const path = m.path.filter((_, i) => i !== index);
        commit({ ...m, path, closed: m.closed && path.length >= 2 });
      }
      setSelection(undefined);
      return true;
    },
    [commit, tool],
  );

  // ------------------------------------------------------------------ saved missions
  const activeSaved = config.missions.find((m) => m.id === config.activeMissionId);
  const dirty = activeSaved
    ? !sameMission(activeSaved.mission, mission) || activeSaved.name !== (config.missionName.trim() || UNTITLED)
    : !isEmptyMission(mission);
  const dirtyRef = useRef(dirty);
  dirtyRef.current = dirty;

  const saveMission = useCallback(
    (opts: { asCopy: boolean }) => {
      const c = configRef.current;
      const savedAt = Date.now();
      let name = c.missionName.trim() || UNTITLED;
      const existing = c.missions.find((m) => m.id === c.activeMissionId);
      if (existing && !opts.asCopy) {
        updateConfig({
          missionName: name,
          missions: c.missions.map((m) =>
            m.id === existing.id ? { ...m, name, mission: missionRef.current, savedAt } : m,
          ),
        });
        return;
      }
      if (opts.asCopy) {
        name = `${name} (copy)`;
      }
      const id = newMissionId();
      updateConfig({
        missionName: name,
        activeMissionId: id,
        missions: [...c.missions, { id, name, mission: missionRef.current, savedAt }],
      });
    },
    [updateConfig],
  );

  const loadMission = useCallback(
    (id: string) => {
      const sm = configRef.current.missions.find((m) => m.id === id);
      if (!sm) {
        return;
      }
      commit(sm.mission);
      updateConfig({ activeMissionId: sm.id, missionName: sm.name });
      setTool("pan");
      mapRef.current?.fitMission(sm.mission);
    },
    [commit, updateConfig],
  );

  const deleteMission = useCallback(
    (id: string) => {
      const c = configRef.current;
      updateConfig({
        missions: c.missions.filter((m) => m.id !== id),
        activeMissionId: c.activeMissionId === id ? null : c.activeMissionId,
      });
    },
    [updateConfig],
  );

  const newMission = useCallback(() => {
    commit(EMPTY_MISSION);
    updateConfig({ activeMissionId: null, missionName: "" });
    setTool("pan");
  }, [commit, updateConfig]);

  // ------------------------------------------------------------------ toast + file import/export
  const [toast, setToast] = useState<{ text: string; kind: "ok" | "error" } | undefined>();
  const toastTimer = useRef<ReturnType<typeof setTimeout>>();
  const showToast = useCallback((text: string, kind: "ok" | "error" = "ok") => {
    setToast({ text, kind });
    if (toastTimer.current) {
      clearTimeout(toastTimer.current);
    }
    toastTimer.current = setTimeout(() => {
      setToast(undefined);
    }, kind === "error" ? 6000 : 3500);
  }, []);
  useEffect(
    () => () => {
      if (toastTimer.current) {
        clearTimeout(toastTimer.current);
      }
    },
    [],
  );

  const writeJson = useCallback(
    (filename: string, data: object, label: string) => {
      saveTextFile(filename, `${JSON.stringify(data, undefined, 2)}\n`)
        .then((res) => {
          if (res === "saved") {
            showToast(`Exported ${label}`);
          }
        })
        .catch((err: unknown) => {
          showToast(`Export failed: ${err instanceof Error ? err.message : String(err)}`, "error");
        });
    },
    [showToast],
  );

  const exportCurrent = useCallback(() => {
    const name = configRef.current.missionName.trim() || UNTITLED;
    writeJson(`${slugify(name)}.mission.json`, missionToFile(name, missionRef.current), `“${name}”`);
  }, [writeJson]);

  const exportOne = useCallback(
    (id: string) => {
      const sm = configRef.current.missions.find((m) => m.id === id);
      if (sm) {
        writeJson(`${slugify(sm.name)}.mission.json`, missionToFile(sm.name, sm.mission), `“${sm.name}”`);
      }
    },
    [writeJson],
  );

  const exportAll = useCallback(() => {
    const all = configRef.current.missions;
    const d = new Date();
    const day = `${d.getFullYear()}-${String(d.getMonth() + 1).padStart(2, "0")}-${String(d.getDate()).padStart(2, "0")}`;
    writeJson(`polaris-missions-${day}.json`, libraryToFile(all), `${all.length} missions`);
  }, [writeJson]);

  const importFiles = useCallback(
    async (files: File[]) => {
      const found: ImportedMission[] = [];
      const errors: string[] = [];
      for (const f of files) {
        try {
          const text = await f.text();
          found.push(...parseMissionFile(text, f.name.replace(/(\.mission)?\.json$/i, "")));
        } catch (err) {
          errors.push(`${f.name}: ${err instanceof Error ? err.message : String(err)}`);
        }
      }
      if (found.length > 0) {
        const c = configRef.current;
        const taken = c.missions.map((m) => m.name);
        const importedAt = Date.now();
        const added: SavedMission[] = found.map((m, i) => {
          const name = uniqueName(m.name, taken);
          taken.push(name);
          return { id: newMissionId(), name, mission: m.mission, savedAt: importedAt + i };
        });
        updateConfig({ missions: [...c.missions, ...added] });
        // A single imported mission opens right away unless there is unsaved work.
        const only = added.length === 1 ? added[0] : undefined;
        if (only && !dirtyRef.current) {
          commit(only.mission);
          updateConfig({ activeMissionId: only.id, missionName: only.name });
          setTool("pan");
          mapRef.current?.fitMission(only.mission);
        }
        const what = added.length === 1 ? `“${added[0]!.name}”` : `${added.length} missions`;
        showToast(
          errors.length > 0 ? `Imported ${what} · ${errors.length} file(s) failed: ${errors.join("; ")}` : `Imported ${what}`,
          errors.length > 0 ? "error" : "ok",
        );
      } else if (errors.length > 0) {
        showToast(`Import failed — ${errors.join("; ")}`, "error");
      }
    },
    [commit, showToast, updateConfig],
  );

  // ------------------------------------------------------------------ vehicle (mission_manager)
  const [vehicleMission, setVehicleMission] = useState<VehicleMission | undefined>();
  const [sending, setSending] = useState(false);
  /** Name + content of the last successful upload from this panel. */
  const [lastSent, setLastSent] = useState<{ name: string; content: string } | undefined>();

  const missionLabel = config.missionName.trim() || UNTITLED;
  const problems = csvProblems(mission);
  const vehicleMatches =
    vehicleMission != undefined &&
    lastSent != undefined &&
    vehicleMission.name === vehicleMissionName(lastSent.name) &&
    lastSent.content === csvContent(lastSent.name, mission) &&
    lastSent.name === missionLabel;

  const sendToVehicle = useCallback(() => {
    if (!context.callService) {
      return;
    }
    const name = configRef.current.missionName.trim() || UNTITLED;
    const m = missionRef.current;
    const csv = missionToCsv(name, m);
    setSending(true);
    const timeout = new Promise<never>((_, reject) => {
      setTimeout(() => {
        reject(new Error("no answer from the vehicle (connected? mission_manager running?)"));
      }, SERVICE_TIMEOUT_MS);
    });
    Promise.race([context.callService(UPLOAD_SERVICE, { name, csv }), timeout])
      .then((res) => {
        const r = (res ?? {}) as { success?: boolean; message?: string };
        if (r.success === true) {
          setLastSent({ name, content: csvContent(name, m) });
          showToast(`Vehicle: ${r.message ?? "mission loaded"}`);
        } else {
          showToast(`Vehicle refused: ${r.message ?? "unknown error"}`, "error");
        }
      })
      .catch((err: unknown) => {
        showToast(`Send failed: ${err instanceof Error ? err.message : String(err)}`, "error");
      })
      .finally(() => {
        setSending(false);
      });
  }, [context, showToast]);

  const exportCsv = useCallback(() => {
    const name = configRef.current.missionName.trim() || UNTITLED;
    const text = missionToCsv(name, missionRef.current);
    saveTextFile(`${vehicleMissionName(name)}.csv`, text, {
      description: "Mission CSV (vehicle)",
      mime: "text/csv",
      ext: ".csv",
    })
      .then((res) => {
        if (res === "saved") {
          showToast(`Exported ${vehicleMissionName(name)}.csv`);
        }
      })
      .catch((err: unknown) => {
        showToast(`Export failed: ${err instanceof Error ? err.message : String(err)}`, "error");
      });
  }, [showToast]);

  const clear = useCallback(
    (target: ClearTarget) => {
      setSelection(undefined);
      const m = missionRef.current;
      if (target === "safe") {
        commit({ ...m, safeArea: [], safeClosed: false });
      } else if (target === "path") {
        commit({ ...m, start: null, path: [], closed: false });
        if (tool === "path") {
          setTool("pan");
        }
      } else if (target === "survey") {
        commit({ ...m, survey: [], surveyClosed: false });
      } else {
        commit(EMPTY_MISSION);
        setTool("pan");
      }
    },
    [commit, tool],
  );

  const selectTool = useCallback((t: Tool) => {
    const m = missionRef.current;
    if (t === "path" && (!m.start || m.type !== "waypoints")) {
      return;
    }
    if (t === "survey" && m.type !== "survey") {
      return;
    }
    setTool(t);
  }, []);

  /** Standard depth for NEW waypoints; existing waypoints keep their own depth (undoable). */
  const setDefaultDepth = useCallback(
    (raw: number) => {
      const m = missionRef.current;
      const defaultDepthM = clampDepth(raw, m.defaultDepthM);
      if (defaultDepthM === m.defaultDepthM) {
        return;
      }
      commit({ ...m, defaultDepthM });
      showToast(`New waypoints: ${formatDepth(defaultDepthM)}`);
    },
    [commit, showToast],
  );

  /** Switch the mission between waypoint path and survey area (both are kept). */
  const setMissionType = useCallback(
    (type: MissionType) => {
      const m = missionRef.current;
      if (m.type !== type) {
        commit({ ...m, type });
      }
      setSelection(undefined);
      setTool("pan");
    },
    [commit],
  );

  // ------------------------------------------------------------------ map
  const mapDivRef = useRef<HTMLDivElement>(null);
  const mapRef = useRef<MapController>();

  const handlers: MapCallbacks = {
    onMapClick: (p, clickCount) => {
      setSelection(undefined);
      if (clickCount > 1) {
        return; // second click of a double-click: handled by onMapDblClick
      }
      const m = missionRef.current;
      if (tool === "safe" && !m.safeClosed) {
        commit({ ...m, safeArea: [...m.safeArea, p] });
      } else if (tool === "start") {
        setStart(p);
      } else if (tool === "path" && m.start) {
        // New waypoints take the mission's standard depth; edit it per waypoint afterwards.
        commit({ ...m, path: [...m.path, { lat: p.lat, lon: p.lon, depthM: m.defaultDepthM }] });
      } else if (tool === "survey" && !m.surveyClosed) {
        commit({ ...m, survey: [...m.survey, p] });
      }
    },
    onMapDblClick: finishDrawing,
    onFirstVertexClick: finishDrawing,
    onHandleMoved: (kind: HandleKind, index, p) => {
      const m = missionRef.current;
      if (kind === "start") {
        commit({ ...m, start: p });
      } else if (kind === "safe") {
        const safeArea = [...m.safeArea];
        safeArea[index] = p;
        commit({ ...m, safeArea });
      } else if (kind === "survey") {
        const survey = [...m.survey];
        survey[index] = p;
        commit({ ...m, survey });
      } else {
        const path = [...m.path];
        path[index] = { ...path[index]!, lat: p.lat, lon: p.lon };
        commit({ ...m, path });
      }
    },
    onHandleDelete: (kind, index) => {
      deletePoint(kind, index);
    },
    onHandleClick: (kind, index) => {
      setSelection((cur) => (cur?.kind === kind && cur.index === index ? undefined : { kind, index }));
    },
    onSnapToStart: () => {
      const m = missionRef.current;
      if (!m.closed) {
        commit({ ...m, closed: true });
      }
      setSelection(undefined);
      setTool("pan");
    },
    onPolygonInsert: (kind: PolygonKind, index: number, p: LatLon) => {
      const m = missionRef.current;
      const list = [...(kind === "safe" ? m.safeArea : m.survey)];
      list.splice(index, 0, p);
      commit(kind === "safe" ? { ...m, safeArea: list } : { ...m, survey: list });
    },
    onCursor: setCursor,
    onViewChange: (view) => {
      updateConfig({ view });
    },
    onUserPan: () => {
      if (configRef.current.followVehicle) {
        updateConfig({ followVehicle: false });
      }
    },
  };
  const handlersRef = useRef(handlers);
  handlersRef.current = handlers;

  useEffect(() => {
    const el = mapDivRef.current;
    if (!el) {
      return undefined;
    }
    // Stable proxy so the controller always calls the latest closures.
    const proxy: MapCallbacks = {
      onMapClick: (...a) => {
        handlersRef.current.onMapClick(...a);
      },
      onMapDblClick: () => {
        handlersRef.current.onMapDblClick();
      },
      onFirstVertexClick: (...a) => {
        handlersRef.current.onFirstVertexClick(...a);
      },
      onHandleMoved: (...a) => {
        handlersRef.current.onHandleMoved(...a);
      },
      onHandleDelete: (...a) => {
        handlersRef.current.onHandleDelete(...a);
      },
      onPolygonInsert: (...a) => {
        handlersRef.current.onPolygonInsert(...a);
      },
      onHandleClick: (...a) => {
        handlersRef.current.onHandleClick(...a);
      },
      onSnapToStart: () => {
        handlersRef.current.onSnapToStart();
      },
      onCursor: (...a) => {
        handlersRef.current.onCursor(...a);
      },
      onViewChange: (...a) => {
        handlersRef.current.onViewChange(...a);
      },
      onUserPan: () => {
        handlersRef.current.onUserPan();
      },
    };
    const ctrl = new MapController(el, proxy, configRef.current.view);
    mapRef.current = ctrl;
    return () => {
      ctrl.destroy();
      mapRef.current = undefined;
    };
  }, []);

  // Watch mode: lock editing.
  const watch = config.mode === "watch";
  useEffect(() => {
    mapRef.current?.setEditable({ editable: !watch });
    if (watch) {
      setTool("pan");
      setSelection(undefined);
    }
  }, [watch]);

  // Drop a selection that no longer points at an existing point.
  const validSelection: Selection =
    selection == undefined
      ? undefined
      : selection.kind === "start"
        ? mission.start
          ? selection
          : undefined
        : selection.index <
            (selection.kind === "safe"
              ? mission.safeArea
              : selection.kind === "survey"
                ? mission.survey
                : mission.path
            ).length
          ? selection
          : undefined;
  const selKey = validSelection ? `${validSelection.kind}:${validSelection.index}` : "";
  useEffect(() => {
    mapRef.current?.setSelection(validSelection);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [selKey, mission, tool]);

  const dark = colorScheme === "dark";
  useEffect(() => {
    mapRef.current?.setBasemap(config.basemap, config.customTileUrl, { dark });
  }, [config.basemap, config.customTileUrl, dark]);

  useEffect(() => {
    const ctrl = mapRef.current;
    if (!ctrl) {
      return;
    }
    ctrl.setTool(tool);
    ctrl.setMission(mission);
    if (tool === "survey" && !mission.surveyClosed && mission.survey.length > 0) {
      ctrl.setRubberAnchors(
        mission.survey[mission.survey.length - 1],
        mission.survey.length >= 2 ? mission.survey[0] : undefined,
      );
    } else if (tool === "safe" && !mission.safeClosed && mission.safeArea.length > 0) {
      ctrl.setRubberAnchors(
        mission.safeArea[mission.safeArea.length - 1],
        mission.safeArea.length >= 2 ? mission.safeArea[0] : undefined,
      );
    } else if (tool === "path" && mission.start) {
      ctrl.setRubberAnchors(
        mission.path[mission.path.length - 1] ?? mission.start,
        mission.closed ? mission.start : undefined,
      );
    } else {
      ctrl.setRubberAnchors(undefined, undefined);
    }
  }, [mission, tool]);

  /** The source's heading if its topic matches and it is recent; else undefined (dot marker). */
  const freshHeading = (s: PositionSource): number | undefined => {
    const h = headingsRef.current.get(s.id);
    if (h?.topic !== s.headingTopic || Math.abs(now - h.at) > HEADING_STALE_MS) {
      return undefined;
    }
    return h.deg;
  };
  // Re-run the map update when a heading turns stale / fresh (time passes without messages).
  const headingFreshKey = config.sources.map((s) => (freshHeading(s) == undefined ? "0" : "1")).join("");

  // Primary = the first visible source (Follow / Center on vehicle / first auto-fit use it).
  const visibleSources = config.sources.filter((s) => s.visible);
  const primary = visibleSources[0];
  const sourcesKey = JSON.stringify(config.sources);
  useEffect(() => {
    mapRef.current?.setSources(
      visibleSources.map((s) => {
        const t = tracksRef.current.get(s.id);
        return {
          id: s.id,
          color: s.color,
          track: t?.track ?? [],
          head: t?.head,
          primary: s === primary,
          headingDeg: freshHeading(s),
        };
      }),
      { follow: config.followVehicle, style: config.trailStyle },
    );
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [trackVersion, sourcesKey, config.followVehicle, config.trailStyle, headingFreshKey]);

  useEffect(() => {
    mapRef.current?.setGnss(config.showGnss ? gnssFix : undefined);
  }, [gnssFix, config.showGnss]);

  // First open without a saved view: fit to the mission, else jump to the first vehicle fix.
  const fittedRef = useRef(config.view != undefined);
  useEffect(() => {
    if (fittedRef.current || !mapRef.current) {
      return;
    }
    if (mapRef.current.fitMission(mission)) {
      fittedRef.current = true;
      return;
    }
    const first = (primary && tracksRef.current.get(primary.id)?.head) ?? gnssFix;
    if (first) {
      mapRef.current.centerOn(first, 17);
      fittedRef.current = true;
    }
  }, [mission, trackVersion, gnssFix, primary]);

  const vehiclePos = primary ? tracksRef.current.get(primary.id)?.head : undefined;
  const fitAll = useCallback(() => {
    const extra = vehiclePos ? [vehiclePos] : [];
    mapRef.current?.fitMission(missionRef.current, extra);
  }, [vehiclePos]);

  // ------------------------------------------------------------------ settings editor
  const settingsActionHandler = useCallback(
    (action: SettingsTreeAction) => {
      if (action.action === "perform-node-action") {
        if (action.payload.id === "clear-mission") {
          commit(EMPTY_MISSION);
          setTool("pan");
        } else if (action.payload.id === "clear-trail") {
          for (const t of tracksRef.current.values()) {
            t.track = t.head ? [t.head] : [];
          }
          setTrackVersion((v) => v + 1);
        } else if (action.payload.id === "add-source") {
          const cur = configRef.current.sources;
          if (cur.length < MAX_SOURCES) {
            const used = new Set(cur.map((x) => x.color));
            const color = SOURCE_COLORS.find((c) => !used.has(c)) ?? SOURCE_COLORS[cur.length % SOURCE_COLORS.length]!;
            updateConfig({
              sources: [
                ...cur,
                { id: `src-${Date.now().toString(36)}`, topic: "", label: "", color, visible: true, headingTopic: "" },
              ],
            });
          }
        } else if (action.payload.id === "remove-source" || action.payload.id === "make-primary") {
          const id = action.payload.path[1];
          const cur = configRef.current.sources;
          const src = cur.find((x) => x.id === id);
          if (src && action.payload.id === "remove-source" && cur.length > 1) {
            updateConfig({ sources: cur.filter((x) => x.id !== id) });
          } else if (src && action.payload.id === "make-primary") {
            updateConfig({ sources: [src, ...cur.filter((x) => x.id !== id)] });
          }
        }
        return;
      }
      const { path, value } = action.payload as { path: readonly string[]; value: unknown };
      // Per-source fields: ["vehicle", <source id>, field]
      if (path[0] === "vehicle" && path.length === 3) {
        const [, id, field] = path;
        updateConfig({
          sources: configRef.current.sources.map((x) => {
            if (x.id !== id) {
              return x;
            }
            switch (field) {
              case "topic":
                return { ...x, topic: typeof value === "string" ? value.trim() : "" };
              case "label":
                return { ...x, label: typeof value === "string" ? value.trim() : "" };
              case "headingTopic":
                return { ...x, headingTopic: typeof value === "string" ? value.trim() : "" };
              case "color":
                return { ...x, color: typeof value === "string" && value ? value : x.color };
              case "visible":
                return { ...x, visible: value === true };
              case undefined:
              default:
                return x;
            }
          }),
        });
        return;
      }
      const key = path[1] ?? "";
      switch (key) {
        case "basemap":
          updateConfig({ basemap: value as Config["basemap"] });
          break;
        case "customTileUrl":
          updateConfig({ customTileUrl: typeof value === "string" ? value : "" });
          break;
        case "gnssTopic":
          updateConfig({ gnssTopic: typeof value === "string" ? value.trim() : "" });
          break;
        case "vehicleHistory": {
          const n = Math.round(Number(value));
          updateConfig({ vehicleHistory: Number.isFinite(n) ? Math.min(100000, Math.max(0, n)) : 0 });
          break;
        }
        case "trailStyle":
          updateConfig({ trailStyle: value === "points" || value === "line" ? value : "points+line" });
          break;
        case "vehicleHistoryMode":
          updateConfig({ vehicleHistoryMode: value === "last" ? "last" : "all" });
          break;
        case "vehicleMinSpacing": {
          const m = Number(value);
          updateConfig({ vehicleMinSpacing: Number.isFinite(m) ? Math.min(50, Math.max(0, m)) : 0 });
          break;
        }
        case "followVehicle":
          updateConfig({ followVehicle: value === true });
          break;
        case "mode":
          updateConfig({ mode: value === "watch" ? "watch" : "plan" });
          break;
        case "defaultDepthM":
          setDefaultDepth(Number(value));
          break;
        case "showGnss":
          updateConfig({ showGnss: value === true });
          break;
        default:
          break;
      }
    },
    [commit, setDefaultDepth, updateConfig],
  );

  useEffect(() => {
    context.updatePanelSettingsEditor({
      actionHandler: settingsActionHandler,
      nodes: buildSettingsNodes(config, topics),
    });
  }, [context, config, topics, settingsActionHandler]);

  // ------------------------------------------------------------------ layout / keyboard
  const rootRef = useRef<HTMLDivElement>(null);

  // Closing the waypoint card (Esc, ×, Delete, undo) removes the focused element and
  // focus falls back to <body>, so the panel's keyboard shortcuts would stop working
  // until the next click. Hand focus back to the panel in that case.
  const prevSelKey = useRef(selKey);
  useEffect(() => {
    const hadSelection = prevSelKey.current !== "";
    prevSelKey.current = selKey;
    if (selKey !== "" || !hadSelection) {
      return;
    }
    const active = document.activeElement;
    if (active == undefined || active === document.body) {
      rootRef.current?.focus({ preventScroll: true });
    }
  }, [selKey]);
  const [size, setSize] = useState({ w: 1000, h: 800 });
  useEffect(() => {
    const el = rootRef.current;
    if (!el) {
      return undefined;
    }
    const ro = new ResizeObserver((entries) => {
      const r = entries[0]?.contentRect;
      if (r) {
        setSize({ w: r.width, h: r.height });
      }
    });
    ro.observe(el);
    return () => {
      ro.disconnect();
    };
  }, []);
  const compact = size.w < 600 || size.h < 460;

  const onKeyDown = (e: KeyboardEvent<HTMLDivElement>) => {
    const target = e.target as HTMLElement;
    if (target.tagName === "INPUT" || target.tagName === "TEXTAREA") {
      return;
    }
    const mod = e.metaKey || e.ctrlKey;
    if (watch) {
      // View only: just "fit".
      if (!mod && (e.key === "f" || e.key === "F")) {
        fitAll();
        e.preventDefault();
        e.stopPropagation();
      }
      return;
    }
    let handled = true;
    if (mod && e.key.toLowerCase() === "z") {
      if (e.shiftKey) {
        redo();
      } else {
        undo();
      }
    } else if (mod && e.key.toLowerCase() === "y") {
      redo();
    } else if (mod && e.key.toLowerCase() === "s") {
      saveMission({ asCopy: false });
    } else if (mod) {
      handled = false;
    } else {
      switch (e.key) {
        case "Escape":
          if (validSelection) {
            setSelection(undefined);
            break;
          }
          // Leave the tool; an unfinished safe area with <3 points stays as a draft.
          if (tool === "safe" && !mission.safeClosed && mission.safeArea.length < 3) {
            setTool("pan");
          } else {
            finishDrawing();
          }
          break;
        case "Enter":
          finishDrawing();
          break;
        case "Backspace":
        case "Delete":
          if (validSelection) {
            deletePoint(validSelection.kind, validSelection.index);
          } else {
            removeLastPoint();
          }
          break;
        case "1":
          selectTool(tool === "safe" ? "pan" : "safe");
          break;
        case "2":
          selectTool(tool === "start" ? "pan" : "start");
          break;
        case "3": {
          const t: Tool = mission.type === "survey" ? "survey" : "path";
          selectTool(tool === t ? "pan" : t);
          break;
        }
        case "4":
          setMissionType(mission.type === "survey" ? "waypoints" : "survey");
          break;
        case "g":
        case "G":
          startFromGnss();
          break;
        case "l":
        case "L":
          toggleLoop();
          break;
        case "f":
        case "F":
          fitAll();
          break;
        default:
          handled = false;
      }
    }
    if (handled) {
      e.preventDefault();
      e.stopPropagation();
    }
  };

  const analysis = useMemo(() => analyzeMission(mission), [mission]);

  return (
    <div
      ref={rootRef}
      className="mp-root"
      data-theme={colorScheme}
      tabIndex={0}
      onKeyDown={onKeyDown}
      onMouseDown={() => rootRef.current?.focus({ preventScroll: true })}
    >
      <div ref={mapDivRef} className="mp-map" />

      <Toolbar
        mode={config.mode}
        onMode={(mode) => {
          updateConfig({ mode });
        }}
        tool={tool}
        onMissionType={setMissionType}
        defaultDepthM={mission.defaultDepthM}
        onDefaultDepth={setDefaultDepth}
        mission={mission}
        gnssFix={gnssFix}
        gnssTopic={config.gnssTopic}
        now={now}
        compact={compact}
        canUndo={past.current.length > 0}
        canRedo={future.current.length > 0}
        onTool={selectTool}
        onGnssStart={startFromGnss}
        onToggleLoop={toggleLoop}
        onUndo={undo}
        onRedo={redo}
        onClear={clear}
      />

      <MissionMenu
        name={config.missionName}
        missions={config.missions}
        activeId={config.activeMissionId}
        dirty={dirty}
        onNameChange={(missionName) => {
          updateConfig({ missionName });
        }}
        onSave={() => {
          saveMission({ asCopy: false });
        }}
        onSaveCopy={() => {
          saveMission({ asCopy: true });
        }}
        onLoad={loadMission}
        onDelete={deleteMission}
        onNew={newMission}
        readOnly={watch}
        onExportCurrent={exportCurrent}
        onExportOne={exportOne}
        onExportAll={exportAll}
        onImportFiles={(files) => {
          void importFiles(files);
        }}
        vehicle={vehicleMission}
        vehicleMatches={vehicleMatches}
        csvProblems={problems}
        sendUnavailable={
          context.callService
            ? undefined
            : "This connection can't call services — connect to the vehicle through foxglove_bridge."
        }
        sendWarning={
          analysis.outsideSegments > 0 || analysis.startOutside
            ? "The path leaves the safe area."
            : undefined
        }
        sending={sending}
        onSendToVehicle={sendToVehicle}
        onExportCsv={exportCsv}
      />

      <div className="mp-group mp-viewbtns">
        <button className="mp-btn" onClick={fitAll} data-tip="Fit mission (F)">
          <IconFit />
        </button>
        <button
          className="mp-btn"
          disabled={!vehiclePos}
          onClick={() => {
            if (vehiclePos) {
              mapRef.current?.centerOn(vehiclePos);
            }
          }}
          data-tip={
            vehiclePos
              ? `Center on ${sourceName(primary)}`
              : `No position on ${primary && primary.topic !== "" ? primary.topic : "(no visible source)"}`
          }
        >
          <IconVehicle />
        </button>
        <button
          className={`mp-btn${config.followVehicle ? " mp-btn--active" : ""}`}
          onClick={() => {
            updateConfig({ followVehicle: !config.followVehicle });
          }}
          aria-pressed={config.followVehicle}
          data-tip={config.followVehicle ? "Following vehicle — click or drag map to stop" : "Follow vehicle"}
        >
          <IconFollow />
        </button>
      </div>

      {config.sources.length >= 2 && (
        <SourcesLegend
          rows={config.sources.map((s): LegendRow => {
            const t = tracksRef.current.get(s.id);
            const ph = primary ? tracksRef.current.get(primary.id)?.head : undefined;
            return {
              id: s.id,
              name: sourceName(s),
              topic: s.topic,
              color: s.color,
              visible: s.visible,
              primary: s === primary,
              ageS: t?.lastAt != undefined ? Math.max(0, (now - t.lastAt) / 1000) : undefined,
              toPrimaryM: t?.head && ph ? distanceM(t.head, ph) : undefined,
            };
          })}
          onToggle={(id) => {
            updateConfig({
              sources: configRef.current.sources.map((x) =>
                x.id === id ? { ...x, visible: !x.visible } : x,
              ),
            });
          }}
        />
      )}

      <SitesMenu
        onGo={(site) => {
          if (configRef.current.followVehicle) {
            updateConfig({ followVehicle: false }); // otherwise follow would pull the map back
          }
          mapRef.current?.flyTo({ lat: site.lat, lon: site.lon }, site.zoom);
          showToast(`Test site: ${site.name}`);
        }}
      />

      {!watch && validSelection?.kind === "path" && mission.path[validSelection.index] && (
        <WaypointInspector
          index={validSelection.index}
          waypoint={mission.path[validSelection.index]!}
          count={mission.path.length}
          defaultDepthM={mission.defaultDepthM}
          onChange={(action: WaypointAction, holdS: number) => {
            const m = missionRef.current;
            const path = [...m.path];
            const i = validSelection.index;
            path[i] = withAction(path[i]!, action, holdS);
            commit({ ...m, path });
            setSelection({ kind: "path", index: i });
          }}
          onDepthChange={(depthM: number) => {
            const m = missionRef.current;
            const path = [...m.path];
            const i = validSelection.index;
            path[i] = { ...path[i]!, depthM: clampDepth(depthM, path[i]!.depthM) };
            commit({ ...m, path });
            setSelection({ kind: "path", index: i });
          }}
          onApplyAll={() => {
            const m = missionRef.current;
            const src = m.path[validSelection.index]!;
            const path = m.path.map((w) => withAction(w, src.action ?? "pass", src.holdS ?? 0));
            commit({ ...m, path });
            setSelection({ kind: "path", index: validSelection.index });
            showToast(`Action applied to all ${path.length} waypoints`);
          }}
          onApplyDepthAll={() => {
            const m = missionRef.current;
            const depthM = m.path[validSelection.index]!.depthM;
            const path = m.path.map((w) => ({ ...w, depthM }));
            commit({ ...m, path });
            setSelection({ kind: "path", index: validSelection.index });
            showToast(`All ${path.length} waypoints at ${formatDepth(depthM)}`);
          }}
          onDelete={() => {
            deletePoint("path", validSelection.index);
          }}
          onClose={() => {
            setSelection(undefined);
          }}
        />
      )}

      <StatusBar
        tool={tool}
        mission={mission}
        analysis={analysis}
        cursor={cursor}
        selection={validSelection}
        watch={watch}
      />

      {toast && <div className={`mp-toast mp-toast--${toast.kind}`}>{toast.text}</div>}
    </div>
  );
}

export function initMissionPlannerPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<MissionPlannerPanel context={context} />);
  return () => {
    root.unmount();
  };
}
