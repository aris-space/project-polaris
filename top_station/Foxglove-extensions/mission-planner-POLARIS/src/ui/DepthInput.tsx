import { ReactElement, useEffect, useState } from "react";

import { DEPTH_STEP_M, clampDepth } from "../types";

type Props = {
  /** Current depth in metres (positive down). */
  value: number;
  onChange: (depthM: number) => void;
  /** Accessible label / tooltip prefix, e.g. "Waypoint depth". */
  label: string;
  id?: string;
  compact?: boolean;
};

/**
 * "− [1.5] m +" depth editor. Buttons step by DEPTH_STEP_M; typed values are
 * committed on Enter / blur (Esc restores), clamped to 0..MAX_DEPTH_M at 0.1 m.
 */
export function DepthInput({ value, onChange, label, id, compact }: Props): ReactElement {
  const [text, setText] = useState(value.toFixed(1));

  // Follow external changes (undo, other waypoint selected, apply-to-all).
  useEffect(() => {
    setText(value.toFixed(1));
  }, [value]);

  const commit = () => {
    const v = clampDepth(text.replace(",", "."), value);
    setText(v.toFixed(1));
    if (v !== value) {
      onChange(v);
    }
  };

  const step = (d: number) => {
    const v = clampDepth(value + d, value);
    setText(v.toFixed(1));
    if (v !== value) {
      onChange(v);
    }
  };

  return (
    <div className={`mp-depth-input${compact === true ? " mp-depth-input--compact" : ""}`}>
      <button
        className="mp-step"
        onClick={() => {
          step(-DEPTH_STEP_M);
        }}
        title={`${label}: −${DEPTH_STEP_M} m (shallower)`}
        aria-label={`${label} shallower`}
      >
        −
      </button>
      <input
        id={id}
        className="mp-input mp-depth-field"
        inputMode="decimal"
        aria-label={label}
        value={text}
        onChange={(e) => {
          setText(e.target.value.replace(/[^0-9.,]/g, ""));
        }}
        onBlur={commit}
        onKeyDown={(e) => {
          if (e.key === "Enter") {
            commit();
            (e.target as HTMLInputElement).blur();
          } else if (e.key === "Escape") {
            setText(value.toFixed(1));
            (e.target as HTMLInputElement).blur();
          }
          e.stopPropagation();
        }}
      />
      <span className="mp-hold-unit">m</span>
      <button
        className="mp-step"
        onClick={() => {
          step(DEPTH_STEP_M);
        }}
        title={`${label}: +${DEPTH_STEP_M} m (deeper)`}
        aria-label={`${label} deeper`}
      >
        +
      </button>
    </div>
  );
}
