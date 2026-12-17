import { ReactElement } from "react";

export type LegendRow = {
  id: string;
  name: string;
  topic: string;
  color: string;
  visible: boolean;
  primary: boolean;
  /** Seconds since the last fix (undefined = none yet). */
  ageS: number | undefined;
  /** Horizontal distance to the primary's latest position [m]. */
  toPrimaryM: number | undefined;
};

type Props = { rows: LegendRow[]; onToggle: (id: string) => void };

function age(s: number | undefined): string {
  if (s == undefined) {
    return "no data";
  }
  if (s < 10) {
    return `${s.toFixed(1)} s`;
  }
  if (s < 120) {
    return `${Math.round(s)} s`;
  }
  return `${Math.round(s / 60)} min`;
}

function dist(m: number | undefined): string {
  if (m == undefined) {
    return "–";
  }
  return m < 10 ? `${m.toFixed(2)} m` : `${m.toFixed(1)} m`;
}

/** Comparison legend for several localisation sources (shown with 2+ sources). */
export function SourcesLegend({ rows, onToggle }: Props): ReactElement {
  return (
    <div className="mp-legend" role="list" aria-label="Localisation sources">
      <div className="mp-legend-head">
        <span>Source</span>
        <span>last fix</span>
        <span>Δ primary</span>
      </div>
      {rows.map((r) => (
        <button
          key={r.id}
          role="listitem"
          className={`mp-legend-row${r.visible ? "" : " mp-legend-row--hidden"}${
            r.ageS == undefined || r.ageS > 5 ? " mp-legend-row--stale" : ""
          }`}
          onClick={() => {
            onToggle(r.id);
          }}
          title={`${r.topic || "(no topic)"} — click to ${r.visible ? "hide" : "show"}`}
        >
          <span className="mp-legend-name">
            <span className="mp-legend-swatch" style={{ background: r.color }} />
            {r.primary && <span className="mp-legend-star">★</span>}
            {r.name}
          </span>
          <span className="mp-legend-age">{age(r.ageS)}</span>
          <span className="mp-legend-dist">{r.primary ? "primary" : dist(r.toPrimaryM)}</span>
        </button>
      ))}
    </div>
  );
}
