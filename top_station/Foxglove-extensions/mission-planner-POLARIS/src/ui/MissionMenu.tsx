import { ReactElement, useEffect, useRef, useState } from "react";

import {
  IconChevron,
  IconDownload,
  IconFolder,
  IconPlus,
  IconSave,
  IconTrash,
  IconUpload,
  IconVehicleSend,
} from "./icons";
import { analyzeMission, formatArea, formatDepthRange, formatDistance } from "../geo";
import { Mission, SavedMission } from "../types";

type Props = {
  name: string;
  missions: SavedMission[];
  activeId: string | null;
  dirty: boolean;
  /** Watch mode: no renaming/saving/deleting/importing — only switching and exporting. */
  readOnly: boolean;
  onNameChange: (name: string) => void;
  onSave: () => void;
  onSaveCopy: () => void;
  onLoad: (id: string) => void;
  onDelete: (id: string) => void;
  onNew: () => void;
  onExportCurrent: () => void;
  onExportOne: (id: string) => void;
  onExportAll: () => void;
  onImportFiles: (files: File[]) => void;
  /** Mission loaded on the vehicle (/mission/active), if any was received. */
  vehicle: VehicleMission | undefined;
  /** The vehicle has exactly this mission (sent from here, unchanged since). */
  vehicleMatches: boolean;
  /** Reasons the mission can't be sent / exported as CSV (empty = OK). */
  csvProblems: string[];
  /** Why sending is impossible right now (no service support), else undefined. */
  sendUnavailable: string | undefined;
  /** Shown before sending (e.g. path leaves the safe area): sending then needs a 2nd click. */
  sendWarning: string | undefined;
  sending: boolean;
  onSendToVehicle: () => void;
  onExportCsv: () => void;
};

export type VehicleMission = {
  name: string;
  id: string;
  waypoints: number;
  transformed: boolean;
  /** Wall-clock ms when the panel received it. */
  receivedAt: number;
};

export const UNTITLED = "Untitled mission";

function vehicleLine(v: VehicleMission | undefined, opts: { matches: boolean }): string {
  if (!v) {
    return "No mission received from the vehicle (connected? mission_manager running?)";
  }
  const t = new Date(v.receivedAt);
  const hhmm = `${String(t.getHours()).padStart(2, "0")}:${String(t.getMinutes()).padStart(2, "0")}`;
  return (
    `On vehicle: ${v.name} · ${v.waypoints} wp · since ${hhmm}` +
    (v.transformed ? "" : " · waiting for GNSS datum") +
    (opts.matches ? " · ✓ this mission" : "")
  );
}

function summary(m: Mission): string {
  const parts: string[] = [];
  if (m.safeClosed) {
    parts.push("safe area");
  }
  const a = analyzeMission(m);
  const wp =
    m.start && (m.path.length > 0 || m.type === "waypoints")
      ? [
          `${m.path.length} wp`,
          formatDistance(a.routeLengthM),
          ...(m.path.length > 0 ? [formatDepthRange(m.path)] : []),
          ...(m.closed ? ["loop"] : []),
        ]
      : [];
  const sv = m.surveyClosed
    ? [`survey ${formatArea(a.surveyAreaM2)}`]
    : m.type === "survey"
      ? ["survey (no area)"]
      : [];
  parts.push(...(m.type === "survey" ? [...sv, ...wp] : [...wp, ...sv]));
  return parts.length > 0 ? parts.join(" · ") : "empty";
}

function formatWhen(ms: number): string {
  const d = new Date(ms);
  const pad = (n: number) => String(n).padStart(2, "0");
  const time = `${pad(d.getHours())}:${pad(d.getMinutes())}`;
  if (d.toDateString() === new Date().toDateString()) {
    return `Today ${time}`;
  }
  return `${pad(d.getDate())}.${pad(d.getMonth() + 1)}.${d.getFullYear()} ${time}`;
}

/** Top-centre mission chip + dropdown: name, save, new, load, delete, import/export. */
export function MissionMenu(props: Props): ReactElement {
  const { name, missions, activeId, dirty, readOnly } = props;
  const [open, setOpen] = useState(false);
  const [confirm, setConfirm] = useState<string | undefined>();
  const rootRef = useRef<HTMLDivElement>(null);
  const inputRef = useRef<HTMLInputElement>(null);
  const fileRef = useRef<HTMLInputElement>(null);

  useEffect(() => {
    if (!open) {
      return undefined;
    }
    const onDown = (e: MouseEvent) => {
      if (rootRef.current && !rootRef.current.contains(e.target as Node)) {
        setOpen(false);
        setConfirm(undefined);
      }
    };
    document.addEventListener("mousedown", onDown);
    return () => {
      document.removeEventListener("mousedown", onDown);
    };
  }, [open]);

  useEffect(() => {
    if (open && !readOnly && activeId == undefined) {
      inputRef.current?.focus();
      inputRef.current?.select();
    }
  }, [open, activeId, readOnly]);

  const sorted = [...missions].sort((a, b) => b.savedAt - a.savedAt);
  const displayName = name.trim() || UNTITLED;

  /** Two-step confirm: first click arms, second click runs. */
  const armed = (key: string, opts: { confirm: boolean }, run: () => void) => () => {
    if (!opts.confirm || confirm === key) {
      setConfirm(undefined);
      run();
    } else {
      setConfirm(key);
    }
  };

  return (
    <div className="mp-mission" ref={rootRef}>
      <button
        className={`mp-mission-chip${open ? " mp-mission-chip--open" : ""}`}
        onClick={() => {
          setOpen((o) => !o);
          setConfirm(undefined);
        }}
        title={
          readOnly ? "Missions — switch or export" : "Missions — save, load, import/export (⌘/Ctrl S saves)"
        }
      >
        <IconFolder />
        <span className="mp-mission-name">{displayName}</span>
        {dirty && !readOnly && <span className="mp-unsaved" title="Unsaved changes" />}
        {props.vehicleMatches && (
          <span className="mp-on-vehicle" title="This mission is loaded on the vehicle">
            ✓ vehicle
          </span>
        )}
        <IconChevron />
      </button>

      {open && (
        <div className="mp-mission-panel">
          {!readOnly && (
            <div className="mp-mission-section">
              <label className="mp-field-label" htmlFor="mp-mission-name">
                Mission name
              </label>
              <div className="mp-name-row">
                <input
                  id="mp-mission-name"
                  ref={inputRef}
                  className="mp-input"
                  value={name}
                  placeholder={UNTITLED}
                  maxLength={80}
                  onChange={(e) => {
                    props.onNameChange(e.target.value);
                  }}
                  onKeyDown={(e) => {
                    if (e.key === "Enter") {
                      props.onSave();
                    } else if (e.key === "Escape") {
                      setOpen(false);
                    }
                    e.stopPropagation();
                  }}
                />
                <button
                  className="mp-primary"
                  onClick={props.onSave}
                  disabled={!dirty && activeId != undefined}
                >
                  <IconSave />
                  {activeId != undefined ? "Save" : "Save new"}
                </button>
              </div>
              <div className="mp-mission-actions">
                <span className="mp-mission-state">
                  {activeId == undefined ? "Not saved yet" : dirty ? "Unsaved changes" : "All changes saved"}
                </span>
                {activeId != undefined && (
                  <button className="mp-link" onClick={props.onSaveCopy}>
                    Save as copy
                  </button>
                )}
                <button
                  className={`mp-link${confirm === "new" ? " mp-link--confirm" : ""}`}
                  onClick={armed("new", { confirm: dirty }, () => {
                    props.onNew();
                    setOpen(false);
                  })}
                >
                  <IconPlus />
                  {confirm === "new" ? "Discard changes?" : "New mission"}
                </button>
              </div>
            </div>
          )}

          <div className="mp-vehicle-section">
            <div className="mp-menu-title">Vehicle</div>
            <div className="mp-vehicle-state">{vehicleLine(props.vehicle, { matches: props.vehicleMatches })}</div>
            {props.csvProblems.length > 0 && (
              <div className="mp-vehicle-problem">{props.csvProblems.join(" ")}</div>
            )}
            {confirm === "send" && props.sendWarning != undefined && (
              <div className="mp-vehicle-problem">{props.sendWarning} Click again to send anyway.</div>
            )}
            <div className="mp-file-row mp-file-row--vehicle">
              {!readOnly && (
                <button
                  className={`mp-file-btn mp-file-btn--primary${
                    confirm === "send" ? " mp-file-btn--confirm" : ""
                  }`}
                  disabled={
                    props.sending || props.csvProblems.length > 0 || props.sendUnavailable != undefined
                  }
                  onClick={armed("send", { confirm: props.sendWarning != undefined }, props.onSendToVehicle)}
                  title={
                    props.sendUnavailable ??
                    "Upload this mission to the vehicle (mission_manager) and make it the loaded mission — no restart needed"
                  }
                >
                  <IconVehicleSend />
                  {props.sending ? "Sending…" : confirm === "send" ? "Send anyway" : "Send to vehicle"}
                </button>
              )}
              <button
                className="mp-file-btn"
                disabled={props.csvProblems.length > 0}
                onClick={props.onExportCsv}
                title="Save the vehicle CSV (lat, lon, depth, action, hold_s, delta_z_m) to a file"
              >
                <IconDownload />
                Export CSV
              </button>
            </div>
          </div>

          <div className="mp-menu-title">Saved missions ({missions.length})</div>
          <div className="mp-mission-list">
            {sorted.length === 0 && (
              <div className="mp-empty">
                {readOnly
                  ? "No saved missions. Switch to Plan mode to create or import one."
                  : "No saved missions yet. Name this mission and press Save, or import a file."}
              </div>
            )}
            {sorted.map((m) => {
              const active = m.id === activeId;
              const loadKey = `load:${m.id}`;
              const delKey = `del:${m.id}`;
              return (
                <div key={m.id} className={`mp-mission-row${active ? " mp-mission-row--active" : ""}`}>
                  <button
                    className="mp-mission-load"
                    onClick={armed(loadKey, { confirm: dirty && !readOnly }, () => {
                      props.onLoad(m.id);
                      setOpen(false);
                    })}
                    title={active ? "Reload this mission" : "Show this mission"}
                  >
                    <span className="mp-mission-row-name">
                      {active && <span className="mp-active-dot" />}
                      {m.name}
                    </span>
                    <span className="mp-mission-row-meta">
                      {confirm === loadKey
                        ? "Unsaved changes will be lost — click again to load"
                        : `${summary(m.mission)} · ${formatWhen(m.savedAt)}`}
                    </span>
                  </button>
                  <button
                    className="mp-icon-btn"
                    onClick={() => {
                      props.onExportOne(m.id);
                    }}
                    title="Export this mission to a JSON file"
                  >
                    <IconDownload />
                  </button>
                  {!readOnly && (
                    <button
                      className={`mp-icon-btn mp-icon-btn--danger${
                        confirm === delKey ? " mp-icon-btn--confirm" : ""
                      }`}
                      onClick={armed(delKey, { confirm: true }, () => {
                        props.onDelete(m.id);
                      })}
                      title={confirm === delKey ? "Click again to delete" : "Delete saved mission"}
                    >
                      {confirm === delKey ? "Delete?" : <IconTrash />}
                    </button>
                  )}
                </div>
              );
            })}
          </div>

          <div className="mp-file-row">
            {!readOnly && (
              <button
                className="mp-file-btn"
                onClick={() => fileRef.current?.click()}
                title="Import mission or library JSON files into the saved missions"
              >
                <IconUpload />
                Import…
              </button>
            )}
            <button
              className="mp-file-btn"
              onClick={props.onExportCurrent}
              title="Export the mission currently on the map to a JSON file"
            >
              <IconDownload />
              Export current
            </button>
            <button
              className="mp-file-btn"
              onClick={props.onExportAll}
              disabled={missions.length === 0}
              title="Export all saved missions into one library JSON file"
            >
              <IconDownload />
              Export all
            </button>
            <input
              ref={fileRef}
              type="file"
              accept=".json,application/json"
              multiple
              style={{ display: "none" }}
              onChange={(e) => {
                const files = e.target.files ? Array.from(e.target.files) : [];
                e.target.value = "";
                if (files.length > 0) {
                  props.onImportFiles(files);
                }
              }}
            />
          </div>
        </div>
      )}
    </div>
  );
}
