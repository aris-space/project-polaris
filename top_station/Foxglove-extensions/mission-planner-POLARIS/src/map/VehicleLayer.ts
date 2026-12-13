import * as L from "leaflet";

import { vehicleIcon } from "./icons";
import { bearingDeg, distanceM } from "../geo";
import { LatLon } from "../types";

const toLL = (p: LatLon): L.LatLng => L.latLng(p.lat, p.lon);

/**
 * Marker + trail of ONE localisation source. The trail polyline is appended incrementally while
 * the history only grows, and rebuilt when the window slides, is cleared or the colour changes.
 */
export class VehicleLayer {
  #map: L.Map;
  #trail?: L.Polyline;
  #trailCount = 0;
  #trailFirst?: LatLon;
  #trailColor = "";
  #heading?: number;
  #headingAnchor?: LatLon;
  #marker?: L.Marker;
  #key = "";

  public constructor(map: L.Map) {
    this.#map = map;
  }

  /** Draw the source; returns the marker position (undefined = nothing to show). */
  public update(
    track: LatLon[],
    head: LatLon | undefined,
    opts: { color: string; primary: boolean },
  ): LatLon | undefined {
    const { color, primary } = opts;
    const last = head ?? track[track.length - 1];
    if (!last) {
      this.remove();
      return undefined;
    }

    // --- trail
    if (track.length < 2) {
      this.#trail?.remove();
      this.#trail = undefined;
    } else if (!this.#trail || this.#trailColor !== color) {
      this.#trail?.remove();
      this.#trail = L.polyline(track.map(toLL), {
        pane: "mp-trail",
        interactive: false,
        color,
        weight: primary ? 2.5 : 2,
        opacity: primary ? 0.85 : 0.75,
      }).addTo(this.#map);
      this.#trailColor = color;
    } else if (track[0] === this.#trailFirst && track.length >= this.#trailCount) {
      for (let i = this.#trailCount; i < track.length; i++) {
        this.#trail.addLatLng(toLL(track[i]!));
      }
    } else {
      this.#trail.setLatLngs(track.map(toLL));
    }
    this.#trailFirst = track[0];
    this.#trailCount = track.length;

    // --- heading: course over ground, only updated after >= 1.5 m of real movement, so GNSS
    // jitter while (nearly) stationary never twists the arrow.
    if (!this.#headingAnchor) {
      this.#headingAnchor = track[0] ?? last;
    }
    if (distanceM(this.#headingAnchor, last) >= 1.5) {
      this.#heading = bearingDeg(this.#headingAnchor, last);
      this.#headingAnchor = last;
    }
    const heading = this.#heading;
    const key = `${color}|${primary ? "p" : "s"}|${heading == undefined ? "dot" : heading.toFixed(0)}`;
    if (!this.#marker) {
      this.#marker = L.marker(toLL(last), {
        icon: vehicleIcon(color, heading, { primary }),
        pane: "mp-vehicle",
        interactive: false,
        keyboard: false,
        zIndexOffset: primary ? 100 : 0,
      }).addTo(this.#map);
    } else {
      this.#marker.setLatLng(toLL(last));
      if (key !== this.#key) {
        this.#marker.setIcon(vehicleIcon(color, heading, { primary }));
        this.#marker.setZIndexOffset(primary ? 100 : 0);
      }
    }
    this.#key = key;
    return last;
  }

  public remove(): void {
    this.#trail?.remove();
    this.#trail = undefined;
    this.#trailCount = 0;
    this.#trailFirst = undefined;
    this.#marker?.remove();
    this.#marker = undefined;
    this.#key = "";
    this.#heading = undefined;
    this.#headingAnchor = undefined;
  }
}
