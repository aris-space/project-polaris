import * as L from "leaflet";

import { TrailPoints } from "./TrailPoints";
import { vehicleIcon } from "./icons";
import { LatLon, TrailStyle } from "../types";

const toLL = (p: LatLon): L.LatLng => L.latLng(p.lat, p.lon);

/**
 * Marker + trail of ONE localisation source, like the Foxglove Map panel: every stored fix is a
 * dot, optionally joined by a thin line, so position jumps stay visible instead of being smoothed
 * into the path. The marker's heading comes from the caller (an odometry / pose topic); without a
 * heading the marker is a plain dot. Nothing is derived from the path direction.
 */
export class VehicleLayer {
  #map: L.Map;
  #line?: L.Polyline;
  #dots?: TrailPoints;
  /** What is drawn: count + first/last point (same object references as the panel's track). */
  #count = 0;
  #first?: LatLon;
  #last?: LatLon;
  #color = "";
  #style: TrailStyle | "" = "";
  #marker?: L.Marker;
  #key = "";

  public constructor(map: L.Map) {
    this.#map = map;
  }

  /** Draw the source; returns the marker position (undefined = nothing to show). */
  public update(
    track: LatLon[],
    head: LatLon | undefined,
    opts: { color: string; primary: boolean; headingDeg: number | undefined; style: TrailStyle },
  ): LatLon | undefined {
    const { color, primary, headingDeg, style } = opts;
    const last = head ?? track[track.length - 1];
    if (!last) {
      this.remove();
      return undefined;
    }
    this.#updateTrail(track, { color, primary, style });

    const key = `${color}|${primary ? "p" : "s"}|${headingDeg == undefined ? "dot" : headingDeg.toFixed(0)}`;
    if (!this.#marker) {
      this.#marker = L.marker(toLL(last), {
        icon: vehicleIcon(color, headingDeg, { primary }),
        pane: "mp-vehicle",
        interactive: false,
        keyboard: false,
        zIndexOffset: primary ? 100 : 0,
      }).addTo(this.#map);
    } else {
      this.#marker.setLatLng(toLL(last));
      if (key !== this.#key) {
        this.#marker.setIcon(vehicleIcon(color, headingDeg, { primary }));
        this.#marker.setZIndexOffset(primary ? 100 : 0);
      }
    }
    this.#key = key;
    return last;
  }

  #updateTrail(
    track: LatLon[],
    { color, primary, style }: { color: string; primary: boolean; style: TrailStyle },
  ): void {
    if (color !== this.#color || style !== this.#style) {
      this.#clearTrail();
      this.#color = color;
      this.#style = style;
    }
    // Pure append (the usual case): same first point, previous last point still in place.
    const append =
      this.#count > 0 &&
      track[0] === this.#first &&
      track.length >= this.#count &&
      track[this.#count - 1] === this.#last;
    const added = append ? track.slice(this.#count) : track;

    const wantLine = style !== "points" && track.length >= 2;
    if (!wantLine) {
      this.#line?.remove();
      this.#line = undefined;
    } else if (!this.#line) {
      this.#line = L.polyline(track.map(toLL), {
        pane: "mp-trail",
        interactive: false,
        color,
        weight: style === "line" ? (primary ? 2.5 : 2) : primary ? 1.4 : 1.1,
        opacity: style === "line" ? 0.85 : 0.5,
      }).addTo(this.#map);
    } else if (append) {
      for (const p of added) {
        this.#line.addLatLng(toLL(p));
      }
    } else {
      this.#line.setLatLngs(track.map(toLL));
    }

    const wantDots = style !== "line" && track.length >= 1;
    if (!wantDots) {
      this.#dots?.remove();
      this.#dots = undefined;
    } else if (!this.#dots) {
      this.#dots = new TrailPoints({ color, radius: primary ? 2.6 : 2.2, pane: "mp-trail" });
      this.#dots.setPoints(track);
      this.#dots.addTo(this.#map);
    } else if (append) {
      if (added.length > 0) {
        this.#dots.addPoints(added);
      }
    } else {
      this.#dots.setPoints(track);
    }

    this.#count = track.length;
    this.#first = track[0];
    this.#last = track[track.length - 1];
  }

  #clearTrail(): void {
    this.#line?.remove();
    this.#line = undefined;
    this.#dots?.remove();
    this.#dots = undefined;
    this.#count = 0;
    this.#first = undefined;
    this.#last = undefined;
  }

  public remove(): void {
    this.#clearTrail();
    this.#color = "";
    this.#style = "";
    this.#marker?.remove();
    this.#marker = undefined;
    this.#key = "";
  }
}
