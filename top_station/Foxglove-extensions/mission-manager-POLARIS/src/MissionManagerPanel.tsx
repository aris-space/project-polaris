// Mission Manager (POLARIS): autonomy control. Activate Nav2, choose / load missions (every file on
// the vehicle with its waypoints), run the mission, go to one waypoint, stop (hold) or abort
// (MANUAL), and follow the run on one progress line.
//
// Backend: autonomy_bringup_pkg/mission_manager (missions) and mission_control (runs). The start-up
// UI's step 11/12 call the same services, so both panels show and control the same run.
// Without service support (a recording) everything still renders from the latched topics.

import { PanelExtensionContext } from "@foxglove/extension";
import {
  ReactElement,
  useCallback,
  useEffect,
  useLayoutEffect,
  useMemo,
  useState,
} from "react";
import { createRoot } from "react-dom/client";

import {
  ACTIVE_TOPIC,
  ActiveMission,
  CATALOG_TOPIC,
  CatalogEntry,
  PHASE_LABEL,
  PROGRESS_TOPIC,
  Progress,
  SRV,
  STATE,
  STATE_LABEL,
  Waypoint,
  formatAction,
  formatDepth,
  isRunning,
  parseActive,
  parseCatalog,
  parseProgress,
} from "./messages";
import "./styles.css";

const SERVICE_TIMEOUT_MS = 8000;
/** /mission/progress is published at 2 Hz; older than this = mission_control not running. */
const PROGRESS_STALE_MS = 5000;

type Reply = { ok: boolean; text: string; at: number };
type Confirm = {
  title: string;
  body: string;
  action: string;
  danger?: boolean;
  run: () => void;
};

function stateTone(state: number): string {
  switch (state) {
    case STATE.STARTING:
    case STATE.NAVIGATING:
    case STATE.AT_WAYPOINT:
      return "run";
    case STATE.HOLDING:
    case STATE.STOPPING:
    case STATE.STOPPED:
      return "hold";
    case STATE.FINISHED:
      return "ok";
    case STATE.ABORTED:
    case STATE.FAILED:
      return "bad";
    default:
      return "idle";
  }
}

function WaypointTable(props: {
  waypoints: Waypoint[];
  progress?: Progress;
  onGo?: (index: number) => void;
  goDisabled?: string;
}): ReactElement {
  const { waypoints, progress, onGo, goDisabled } = props;
  return (
    <table className="mm-wps">
      <thead>
        <tr>
          <th>#</th>
          <th>Action</th>
          <th>Depth</th>
          <th>Position</th>
          {progress && <th>Status</th>}
          {onGo && <th />}
        </tr>
      </thead>
      <tbody>
        {waypoints.map((w, i) => {
          const n = i + 1;
          let status = "";
          let cls = "";
          if (progress) {
            const active =
              isRunning(progress) || progress.state === STATE.HOLDING;
            if (active && progress.current === n) {
              cls = "mm-wp--current";
              status =
                progress.state === STATE.AT_WAYPOINT
                  ? `▶ ${PHASE_LABEL[progress.phase] ?? "at waypoint"}`
                  : progress.state === STATE.HOLDING
                    ? "▶ holding"
                    : "▶ going";
            } else if (progress.missed.includes(n)) {
              cls = "mm-wp--missed";
              status = "✗ missed";
            } else if (progress.reached.includes(n)) {
              cls = "mm-wp--done";
              status = "✓ reached";
            }
          }
          return (
            <tr key={n} className={cls}>
              <td className="mm-num">{n}</td>
              <td>
                <span className={`mm-act mm-act--${w.action}`}>
                  {formatAction(w)}
                </span>
              </td>
              <td className="mm-num">{formatDepth(w)}</td>
              <td className="mm-pos">
                {w.lat.toFixed(6)}, {w.lon.toFixed(6)}
              </td>
              {progress && <td className="mm-status">{status}</td>}
              {onGo && (
                <td>
                  <button
                    className="mm-btn mm-btn--small"
                    disabled={goDisabled != undefined}
                    title={goDisabled ?? `Go to waypoint ${n} and hold there`}
                    onClick={() => {
                      onGo(n);
                    }}
                  >
                    Go here
                  </button>
                </td>
              )}
            </tr>
          );
        })}
      </tbody>
    </table>
  );
}

function MissionManagerPanel({
  context,
}: {
  context: PanelExtensionContext;
}): ReactElement {
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const [colorScheme, setColorScheme] = useState<"dark" | "light">("dark");
  const [catalog, setCatalog] = useState<CatalogEntry[] | undefined>();
  const [active, setActive] = useState<ActiveMission | undefined>();
  const [progress, setProgress] = useState<Progress | undefined>();
  const [now, setNow] = useState(() => Date.now());
  const [expanded, setExpanded] = useState<string | undefined>();
  const [busy, setBusy] = useState<string | undefined>();
  const [reply, setReply] = useState<Reply | undefined>();
  const [confirm, setConfirm] = useState<Confirm | undefined>();
  const [showLog, setShowLog] = useState(false);

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      setRenderDone(() => done);
      if (renderState.colorScheme) {
        setColorScheme(renderState.colorScheme);
      }
      setNow(Date.now());
      for (const ev of renderState.currentFrame ?? []) {
        if (ev.topic === CATALOG_TOPIC) {
          const c = parseCatalog(ev.message);
          if (c) {
            setCatalog(c);
          }
        } else if (ev.topic === ACTIVE_TOPIC) {
          const a = parseActive(ev.message);
          if (a) {
            setActive(a);
          }
        } else if (ev.topic === PROGRESS_TOPIC) {
          const p = parseProgress(ev.message, Date.now());
          if (p) {
            setProgress(p);
          }
        }
      }
    };
    context.watch("currentFrame");
    context.watch("colorScheme");
    context.subscribe([
      { topic: CATALOG_TOPIC },
      { topic: ACTIVE_TOPIC },
      { topic: PROGRESS_TOPIC },
    ]);
    context.setDefaultPanelTitle("Mission Manager");
  }, [context]);

  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  // Tick so "stale" is detected without new messages.
  useEffect(() => {
    const id = setInterval(() => {
      setNow(Date.now());
    }, 1000);
    return () => {
      clearInterval(id);
    };
  }, []);

  const canCall = context.callService != undefined;
  const live = progress != undefined && now - progress.at < PROGRESS_STALE_MS;
  const running = live && isRunning(progress);

  const call = useCallback(
    (label: string, service: string, request: Record<string, unknown> = {}) => {
      if (!context.callService) {
        return;
      }
      setBusy(label);
      const timeout = new Promise<never>((_, reject) => {
        setTimeout(() => {
          reject(
            new Error("no answer from the vehicle (connected? node running?)"),
          );
        }, SERVICE_TIMEOUT_MS);
      });
      Promise.race([context.callService(service, request), timeout])
        .then((res) => {
          const r = (res ?? {}) as { success?: boolean; message?: string };
          setReply({
            ok: r.success === true,
            text: `${label}: ${r.message ?? (r.success === true ? "ok" : "refused")}`,
            at: Date.now(),
          });
        })
        .catch((err: unknown) => {
          setReply({
            ok: false,
            text: `${label}: ${err instanceof Error ? err.message : String(err)}`,
            at: Date.now(),
          });
        })
        .finally(() => {
          setBusy(undefined);
        });
    },
    [context],
  );

  // Why "start" buttons are disabled (undefined = enabled).
  const startBlocked: string | undefined = !canCall
    ? "This connection can't call services (open a live foxglove_bridge connection)"
    : !live
      ? "No /mission/progress: is mission_control running?"
      : running
        ? "A run is in progress: Stop or Abort first"
        : !progress.nav2Active
          ? "Nav2 is not active: Activate Nav2 first"
          : !active
            ? "No mission loaded"
            : !active.transformed
              ? "The mission waits for the GNSS datum"
              : busy != undefined
                ? "Waiting for the vehicle's answer"
                : undefined;

  const runMission = () => {
    if (!active) {
      return;
    }
    setConfirm({
      title: "Run mission",
      body: `Arm and switch to GUIDED, then run ALL ${active.waypoints.length} waypoints of "${active.name}"? At the end it disarms and switches to MANUAL.`,
      action: "Run mission",
      run: () => {
        call("Run", SRV.run);
      },
    });
  };
  const goTo = (n: number) => {
    setConfirm({
      title: `Go to waypoint ${n}`,
      body: `Arm and switch to GUIDED, drive to waypoint ${n} of "${active?.name ?? ""}" and hold there (armed + GUIDED) until you stop or abort.`,
      action: `Go to waypoint ${n}`,
      run: () => {
        call(`Go to ${n}`, SRV.goTo, { index: n });
      },
    });
  };
  const abort = () => {
    setConfirm({
      title: "Abort → MANUAL",
      body: "Cancel the run, switch the Pixhawk to MANUAL and disarm?",
      action: "Abort",
      danger: true,
      run: () => {
        call("Abort", SRV.abort);
      },
    });
  };
  const load = (e: CatalogEntry) => {
    call(`Load ${e.name}`, SRV.load, { path: e.file });
  };

  const tone = live ? stateTone(progress.state) : "idle";
  const bar = useMemo(() => {
    if (!progress || progress.total <= 0) {
      return 0;
    }
    return Math.min(
      1,
      (progress.reached.length + progress.missed.length) / progress.total,
    );
  }, [progress]);

  const pxText = !live
    ? "–"
    : progress.pxMode === ""
      ? "no heartbeat"
      : `${progress.pxMode} · ${progress.armed ? "ARMED" : "disarmed"}`;

  return (
    <div className="mm-root" data-theme={colorScheme}>
      <header className="mm-head">
        <div className="mm-title">Mission Manager</div>
        <div className="mm-chips">
          <span
            className={`mm-chip ${live && progress.nav2Active ? "mm-chip--ok" : "mm-chip--bad"}`}
          >
            Nav2 {live ? (progress.nav2Active ? "active" : "inactive") : "?"}
          </span>
          {live && !progress.nav2Active && (
            <button
              className="mm-btn mm-btn--small"
              disabled={!canCall || busy != undefined || running}
              onClick={() => {
                call("Activate Nav2", SRV.activateNav2);
              }}
            >
              Activate Nav2
            </button>
          )}
          <span
            className={`mm-chip ${live && progress.pxMode === "GUIDED" && progress.armed ? "mm-chip--ok" : ""}`}
          >
            Pixhawk {pxText}
          </span>
        </div>
      </header>

      {!canCall && (
        <div className="mm-banner">
          Read-only: this connection can&apos;t call services (recording, or no
          foxglove_bridge).
        </div>
      )}

      <section className={`mm-card mm-progress mm-tone--${tone}`}>
        <div className="mm-progress-top">
          <span className="mm-state">
            {live ? (STATE_LABEL[progress.state] ?? "?") : "No status"}
          </span>
          {live && progress.total > 0 && (
            <span className="mm-count">
              {progress.reached.length}/{progress.total} reached
              {progress.missed.length > 0
                ? ` · ${progress.missed.length} missed`
                : ""}
            </span>
          )}
        </div>
        <div className="mm-text" aria-live="polite">
          {live
            ? progress.text
            : "No /mission/progress: is mission_control running (autonomy launched)?"}
        </div>
        {live && progress.total > 0 && (
          <div className="mm-bar" title="waypoints done">
            <div
              className="mm-bar-fill"
              style={{ width: `${(bar * 100).toFixed(1)}%` }}
            />
          </div>
        )}
        {live &&
          progress.state === STATE.AT_WAYPOINT &&
          progress.phaseDurationS > 0 && (
            <div
              className="mm-bar mm-bar--phase"
              title={PHASE_LABEL[progress.phase] ?? ""}
            >
              <div
                className="mm-bar-fill"
                style={{
                  width: `${Math.min(100, (progress.phaseElapsedS / progress.phaseDurationS) * 100).toFixed(1)}%`,
                }}
              />
            </div>
          )}
        <div className="mm-controls">
          <button
            className="mm-btn mm-btn--primary"
            disabled={startBlocked != undefined}
            title={startBlocked ?? "Run all waypoints of the loaded mission"}
            onClick={runMission}
          >
            ▶ Run mission
          </button>
          <button
            className="mm-btn mm-btn--hold"
            disabled={!canCall || busy != undefined}
            title="Cancel the run; stay armed + GUIDED holding position and depth"
            onClick={() => {
              call("Stop", SRV.stopHold);
            }}
          >
            ■ Stop → hold
          </button>
          <button
            className="mm-btn mm-btn--danger"
            disabled={!canCall}
            title="Cancel the run, MANUAL + disarm"
            onClick={abort}
          >
            ✕ Abort → MANUAL
          </button>
        </div>
        {reply && now - reply.at < 15000 && (
          <div
            className={`mm-reply ${reply.ok ? "mm-reply--ok" : "mm-reply--bad"}`}
            role="status"
          >
            {reply.text}
          </div>
        )}
        {busy && <div className="mm-reply">{busy}…</div>}
        {live && progress.log.length > 0 && (
          <div className="mm-log">
            <button
              className="mm-link"
              onClick={() => {
                setShowLog(!showLog);
              }}
            >
              {showLog ? "▾" : "▸"} Output
            </button>
            {showLog && <pre>{progress.log.join("\n")}</pre>}
          </div>
        )}
      </section>

      <section className="mm-card">
        <div className="mm-card-head">
          <span className="mm-h">Loaded mission</span>
          {active && (
            <span className="mm-sub">
              {active.name} · {active.waypoints.length} waypoints
              {active.transformed ? "" : " · waiting for the GNSS datum"}
            </span>
          )}
        </div>
        {active ? (
          <WaypointTable
            waypoints={active.waypoints}
            progress={live ? progress : undefined}
            onGo={goTo}
            goDisabled={startBlocked}
          />
        ) : (
          <div className="mm-empty">
            No mission loaded (is mission_manager running?)
          </div>
        )}
      </section>

      <section className="mm-card">
        <div className="mm-card-head">
          <span className="mm-h">Missions on the vehicle</span>
          <button
            className="mm-btn mm-btn--small mm-btn--ghost"
            disabled={!canCall || busy != undefined}
            title="Rescan the mission folders"
            onClick={() => {
              call("Refresh", SRV.refresh);
            }}
          >
            ↻ Refresh
          </button>
        </div>
        {catalog == undefined ? (
          <div className="mm-empty">
            No catalog yet (/mission_manager/catalog)
          </div>
        ) : catalog.length === 0 ? (
          <div className="mm-empty">No mission files on the vehicle</div>
        ) : (
          <ul className="mm-list">
            {catalog.map((e) => {
              const isActive = active?.file === e.file;
              const open = expanded === e.path;
              const loadBlocked = !canCall
                ? "Read-only connection"
                : running
                  ? "A run is in progress"
                  : !e.valid
                    ? e.error
                    : busy != undefined
                      ? "Waiting for the vehicle's answer"
                      : undefined;
              return (
                <li
                  key={e.path}
                  className={`mm-item${isActive ? " mm-item--active" : ""}${e.valid ? "" : " mm-item--bad"}`}
                >
                  <div className="mm-item-row">
                    <button
                      className="mm-expand"
                      aria-expanded={open}
                      onClick={() => {
                        setExpanded(open ? undefined : e.path);
                      }}
                    >
                      <span className="mm-chev">{open ? "▾" : "▸"}</span>
                      <span className="mm-name">{e.name}</span>
                      <span className={`mm-badge mm-badge--${e.source}`}>
                        {e.source === "uploaded" ? "uploaded" : "built-in"}
                      </span>
                      <span className="mm-sub">
                        {e.valid ? `${e.waypoints.length} wp` : "invalid"}
                      </span>
                      {isActive && (
                        <span className="mm-badge mm-badge--loaded">
                          loaded
                        </span>
                      )}
                    </button>
                    <button
                      className="mm-btn mm-btn--small"
                      disabled={loadBlocked != undefined || isActive}
                      title={
                        isActive
                          ? "Already loaded"
                          : (loadBlocked ?? `Load ${e.file} (no restart)`)
                      }
                      onClick={() => {
                        load(e);
                      }}
                    >
                      Load
                    </button>
                  </div>
                  {open &&
                    (e.valid ? (
                      <WaypointTable waypoints={e.waypoints} />
                    ) : (
                      <div className="mm-error">{e.error}</div>
                    ))}
                </li>
              );
            })}
          </ul>
        )}
      </section>

      {confirm && (
        <div
          className="mm-modal"
          role="dialog"
          aria-modal="true"
          aria-label={confirm.title}
        >
          <div className="mm-modal-box">
            <div className="mm-h">{confirm.title}</div>
            <p>{confirm.body}</p>
            <div className="mm-modal-actions">
              <button
                className="mm-btn mm-btn--ghost"
                onClick={() => {
                  setConfirm(undefined);
                }}
              >
                Cancel
              </button>
              <button
                className={`mm-btn ${confirm.danger === true ? "mm-btn--danger" : "mm-btn--primary"}`}
                onClick={() => {
                  const c = confirm;
                  setConfirm(undefined);
                  c.run();
                }}
              >
                {confirm.action}
              </button>
            </div>
          </div>
        </div>
      )}
    </div>
  );
}

export function initMissionManagerPanel(
  context: PanelExtensionContext,
): () => void {
  const root = createRoot(context.panelElement);
  root.render(<MissionManagerPanel context={context} />);
  return () => {
    root.unmount();
  };
}
