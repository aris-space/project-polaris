// Start-up checklist panel. Renders /startup/state (JSON from config_pkg/startup_manager) and sends
// button presses as JSON on /startup/command. Everything shown (steps, texts, buttons, checks) comes
// from the manager, so changing the checklist needs no rebuild of this panel.
import { PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useEffect, useLayoutEffect, useState } from "react";
import { createRoot } from "react-dom/client";

const STATE_TOPIC = "/startup/state";
const COMMAND_TOPIC = "/startup/command";
const STALE_S = 4;

type Level = "ok" | "warn" | "fail" | "idle";

type CheckRow = { level: Level; label: string; value: string };
type ArgSpec = { name: string; label?: string; type: string; default?: unknown; choices?: string[] };
type LastResult = { status: string; message: string; time_s: number; exit_code: number | null } | null;
type Action = {
  id: string;
  label: string;
  kind: string;
  args: ArgSpec[];
  confirm: string | null;
  once_warning: string | null;
  long_running: boolean;
  enabled: boolean;
  visible: boolean;
  running: boolean;
  ran: boolean;
  last: LastResult;
};
type Step = {
  id: string;
  label: string;
  hint: string;
  requires: string[];
  blocked_by: string[];
  checks: CheckRow[];
  level: Level;
  ready: boolean;
  actions: Action[];
  log: string[];
};
type State = { time_s: number; steps: Step[] };

type Pending = { step: Step; action: Action; args: Record<string, string>; force: boolean; text: string };

const COLORS: Record<Level, string> = { ok: "#2fb85a", warn: "#e0a422", fail: "#e04848", idle: "#8a8f98" };

function Dot({ level }: { level: Level }): ReactElement {
  return (
    <span
      style={{
        display: "inline-block",
        width: 10,
        height: 10,
        borderRadius: 5,
        marginRight: 6,
        flex: "0 0 auto",
        background: COLORS[level] ?? COLORS.idle,
      }}
    />
  );
}

function StartupPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [state, setState] = useState<State | undefined>();
  const [receivedAt, setReceivedAt] = useState<number>(0);
  const [now, setNow] = useState<number>(Date.now());
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const [argValues, setArgValues] = useState<Record<string, string>>({});
  const [pending, setPending] = useState<Pending | undefined>();
  const [collapsed, setCollapsed] = useState<Record<string, boolean>>({});
  const [openLogs, setOpenLogs] = useState<Record<string, boolean>>({});

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      setRenderDone(() => done);
      const msgs = renderState.currentFrame;
      if (msgs && msgs.length > 0) {
        for (let i = msgs.length - 1; i >= 0; i--) {
          const ev = msgs[i];
          if (ev?.topic === STATE_TOPIC) {
            try {
              const data = (ev.message as { data: string }).data;
              setState(JSON.parse(data) as State);
              setReceivedAt(Date.now());
            } catch {
              // ignore a malformed message
            }
            break;
          }
        }
      }
    };
    context.watch("currentFrame");
    context.subscribe([{ topic: STATE_TOPIC }]);
    context.advertise?.(COMMAND_TOPIC, "std_msgs/String");
    return () => {
      context.unadvertise?.(COMMAND_TOPIC);
    };
  }, [context]);

  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  useEffect(() => {
    const id = setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(id);
  }, []);

  const send = (stepId: string, actionId: string, extra: Record<string, unknown>) => {
    if (!context.publish) {
      return;
    }
    context.publish(COMMAND_TOPIC, { data: JSON.stringify({ step: stepId, action: actionId, ...extra }) });
  };

  const argKey = (stepId: string, actionId: string, name: string) => `${stepId}/${actionId}/${name}`;

  const collectArgs = (step: Step, action: Action): Record<string, string> => {
    const out: Record<string, string> = {};
    for (const spec of action.args) {
      const v = argValues[argKey(step.id, action.id, spec.name)];
      out[spec.name] = v ?? String(spec.default ?? "");
    }
    return out;
  };

  const press = (step: Step, action: Action) => {
    const args = collectArgs(step, action);
    const reasons: string[] = [];
    if (!action.enabled && step.blocked_by.length > 0) {
      reasons.push(`Not ready yet: ${step.blocked_by.join(", ")}. Run anyway?`);
    }
    if (action.once_warning && action.ran) {
      reasons.push(action.once_warning);
    }
    if (action.confirm) {
      reasons.push(action.confirm);
    }
    const force = reasons.length > 0 && (!action.enabled || (action.once_warning != null && action.ran));
    if (reasons.length > 0) {
      setPending({ step, action, args, force, text: reasons.join(" ") });
    } else {
      send(step.id, action.id, { args, force: false });
    }
  };

  const stale = state == undefined || (now - receivedAt) / 1000 > STALE_S;
  const canPublish = context.publish != undefined;

  const s = {
    root: {
      fontFamily: "system-ui, sans-serif",
      fontSize: 13,
      padding: 8,
      height: "100%",
      overflowY: "auto" as const,
      boxSizing: "border-box" as const,
    },
    card: {
      border: "1px solid rgba(128,128,128,0.35)",
      borderRadius: 6,
      padding: "6px 8px",
      marginBottom: 6,
    },
    header: { display: "flex", alignItems: "center", cursor: "pointer", fontWeight: 600 },
    hint: { opacity: 0.75, margin: "2px 0 4px 16px" },
    row: { display: "flex", alignItems: "center", marginLeft: 16, lineHeight: "18px" },
    actions: { display: "flex", flexWrap: "wrap" as const, gap: 6, margin: "6px 0 2px 16px", alignItems: "center" },
    button: (enabled: boolean, danger = false) => ({
      padding: "3px 10px",
      borderRadius: 4,
      border: "1px solid rgba(128,128,128,0.5)",
      background: danger ? "#b83232" : enabled ? "#2a6fd6" : "rgba(128,128,128,0.25)",
      color: danger || enabled ? "#fff" : "inherit",
      cursor: "pointer",
    }),
    input: { width: 110, padding: "2px 4px" },
    last: { marginLeft: 16, opacity: 0.8, fontSize: 12 },
    log: {
      marginLeft: 16,
      fontFamily: "monospace",
      fontSize: 11,
      whiteSpace: "pre-wrap" as const,
      background: "rgba(128,128,128,0.12)",
      padding: 4,
      borderRadius: 4,
    },
    banner: { padding: 6, marginBottom: 6, borderRadius: 4, background: "rgba(224,72,72,0.2)" },
    modal: {
      position: "sticky" as const,
      top: 0,
      zIndex: 2,
      padding: 8,
      marginBottom: 8,
      borderRadius: 6,
      border: "2px solid #e0a422",
      background: "rgba(40,40,40,0.95)",
      color: "#fff",
    },
  };

  return (
    <div style={s.root}>
      {!canPublish && (
        <div style={s.banner}>This connection cannot publish: buttons are disabled (open a live connection).</div>
      )}
      {stale && (
        <div style={s.banner}>
          No {STATE_TOPIC}
          {state ? ` for ${Math.round((now - receivedAt) / 1000)} s` : ""} — is startup_manager running
          (base.launch.py)?
        </div>
      )}
      {pending && (
        <div style={s.modal}>
          <div style={{ marginBottom: 6 }}>
            <b>{pending.action.label}</b>: {pending.text}
          </div>
          <button
            style={s.button(true)}
            onClick={() => {
              send(pending.step.id, pending.action.id, { args: pending.args, force: pending.force });
              setPending(undefined);
            }}
          >
            Yes
          </button>{" "}
          <button style={s.button(false)} onClick={() => setPending(undefined)}>
            Cancel
          </button>
        </div>
      )}
      {state?.steps.map((step) => {
        const isCollapsed = collapsed[step.id] ?? false;
        const visibleActions = step.actions.filter((a) => a.visible);
        return (
          <div key={step.id} style={{ ...s.card, borderLeft: `4px solid ${COLORS[step.level] ?? COLORS.idle}` }}>
            <div style={s.header} onClick={() => setCollapsed({ ...collapsed, [step.id]: !isCollapsed })}>
              <Dot level={step.level} />
              <span style={{ flex: 1 }}>{step.label}</span>
              <span style={{ fontWeight: 400, opacity: 0.8 }}>
                {step.ready
                  ? "ready"
                  : step.blocked_by.length > 0
                    ? `waiting for ${step.blocked_by.join(", ")}`
                    : ""}
              </span>
            </div>
            {!isCollapsed && (
              <>
                {step.hint && <div style={s.hint}>{step.hint}</div>}
                {step.checks.map((c, i) => (
                  <div key={i} style={s.row}>
                    <Dot level={c.level} />
                    <span style={{ minWidth: 150 }}>{c.label}</span>
                    <span style={{ opacity: 0.85 }}>{c.value}</span>
                  </div>
                ))}
                {visibleActions.length > 0 && (
                  <div style={s.actions}>
                    {visibleActions.map((a) => (
                      <span key={a.id} style={{ display: "inline-flex", gap: 4, alignItems: "center" }}>
                        {a.args.map((spec) => {
                          const k = argKey(step.id, a.id, spec.name);
                          const value = argValues[k] ?? String(spec.default ?? "");
                          return spec.type === "choice" ? (
                            <select
                              key={k}
                              value={value}
                              title={spec.label}
                              onChange={(e) => setArgValues({ ...argValues, [k]: e.target.value })}
                            >
                              {(spec.choices ?? []).map((c) => (
                                <option key={c} value={c}>
                                  {spec.label ? `${spec.label} ${c}` : c}
                                </option>
                              ))}
                            </select>
                          ) : (
                            <input
                              key={k}
                              style={s.input}
                              value={value}
                              placeholder={spec.label}
                              title={spec.label}
                              onChange={(e) => setArgValues({ ...argValues, [k]: e.target.value })}
                            />
                          );
                        })}
                        {a.running && a.long_running ? (
                          <button style={s.button(true, true)} onClick={() => send(step.id, a.id, { op: "stop" })}>
                            Stop {a.label.replace(/^Start /, "")}
                          </button>
                        ) : (
                          <button
                            style={s.button(a.enabled && canPublish && !a.running)}
                            disabled={!canPublish}
                            onClick={() => press(step, a)}
                          >
                            {a.running ? `${a.label} …` : a.label}
                          </button>
                        )}
                      </span>
                    ))}
                  </div>
                )}
                {step.actions
                  .filter((a) => a.last)
                  .map((a) => (
                    <div key={`last-${a.id}`} style={s.last}>
                      {a.label}: {a.last?.status}
                      {a.last?.exit_code != null ? ` (exit ${a.last.exit_code})` : ""} — {a.last?.message}
                    </div>
                  ))}
                {step.log.length > 0 && (
                  <div style={{ marginTop: 4 }}>
                    <span
                      style={{ marginLeft: 16, cursor: "pointer", fontSize: 12, textDecoration: "underline" }}
                      onClick={() => setOpenLogs({ ...openLogs, [step.id]: !(openLogs[step.id] ?? false) })}
                    >
                      {openLogs[step.id] ? "hide log" : "show log"}
                    </span>
                    {openLogs[step.id] && <div style={s.log}>{step.log.join("\n")}</div>}
                  </div>
                )}
              </>
            )}
          </div>
        );
      })}
    </div>
  );
}

export function initStartupPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<StartupPanel context={context} />);
  return () => {
    root.unmount();
  };
}
