import * as L from "leaflet";

import { LatLon } from "../types";

/**
 * One dot per stored fix, drawn on a single canvas (the trail can hold 200k points, far too many
 * for Leaflet markers). New points are painted incrementally; a full redraw only happens when the
 * view changes or the point list is rebuilt. Hidden during zoom animations, redrawn on zoomend.
 */
export class TrailPoints extends L.Layer {
  #points: LatLon[] = [];
  #color: string;
  #radius: number;
  #canvas?: HTMLCanvasElement;
  #paneName: string;
  #frame = 0;

  public constructor(opts: { color: string; radius: number; pane: string }) {
    super();
    this.#color = opts.color;
    this.#radius = opts.radius;
    this.#paneName = opts.pane;
  }

  public override onAdd(map: L.Map): this {
    const canvas = L.DomUtil.create("canvas", "mp-trail-points leaflet-zoom-hide");
    canvas.style.pointerEvents = "none";
    map.getPane(this.#paneName)?.appendChild(canvas);
    this.#canvas = canvas;
    map.on("moveend zoomend resize viewreset", this.#redraw, this);
    this.#redraw();
    return this;
  }

  public override onRemove(map: L.Map): this {
    map.off("moveend zoomend resize viewreset", this.#redraw, this);
    cancelAnimationFrame(this.#frame);
    this.#canvas?.remove();
    this.#canvas = undefined;
    return this;
  }

  /** Replace all points (window slid, cleared, ...). */
  public setPoints(points: LatLon[]): void {
    this.#points = points.slice();
    this.#schedule();
  }

  /** Append points without repainting the existing ones. */
  public addPoints(points: LatLon[]): void {
    const start = this.#points.length;
    this.#points.push(...points);
    if (this.#canvas) {
      this.#paint(start);
    }
  }

  public setColor(color: string): void {
    if (color !== this.#color) {
      this.#color = color;
      this.#schedule();
    }
  }

  public get count(): number {
    return this.#points.length;
  }

  #schedule(): void {
    cancelAnimationFrame(this.#frame);
    this.#frame = requestAnimationFrame(() => {
      this.#redraw();
    });
  }

  #redraw(): void {
    const map = this._map as L.Map | undefined;
    const canvas = this.#canvas;
    if (!map || !canvas) {
      return;
    }
    const size = map.getSize();
    const dpr = window.devicePixelRatio > 0 ? window.devicePixelRatio : 1;
    canvas.width = Math.round(size.x * dpr);
    canvas.height = Math.round(size.y * dpr);
    canvas.style.width = `${size.x}px`;
    canvas.style.height = `${size.y}px`;
    // The pane moves with the map while panning; pin the canvas to the container's top-left.
    L.DomUtil.setPosition(canvas, map.containerPointToLayerPoint([0, 0]));
    this.#paint(0);
  }

  #paint(from: number): void {
    const map = this._map as L.Map | undefined;
    const canvas = this.#canvas;
    const ctx = canvas?.getContext("2d");
    if (!map || !canvas || !ctx) {
      return;
    }
    const dpr = window.devicePixelRatio > 0 ? window.devicePixelRatio : 1;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (from === 0) {
      ctx.clearRect(0, 0, canvas.width, canvas.height);
    }
    const size = map.getSize();
    const r = this.#radius;
    // Canvas origin = container point (0,0) at the last full redraw; after a pan without moveend
    // (not possible: incremental paints only happen between moveends) this stays valid.
    const origin = map.layerPointToContainerPoint(L.DomUtil.getPosition(canvas));
    ctx.fillStyle = this.#color;
    ctx.strokeStyle = "rgba(0,0,0,0.45)";
    ctx.lineWidth = 0.75;
    ctx.beginPath();
    for (let i = from; i < this.#points.length; i++) {
      const p = this.#points[i]!;
      const c = map.latLngToContainerPoint([p.lat, p.lon]);
      const x = c.x - origin.x;
      const y = c.y - origin.y;
      if (x < -r || y < -r || x > size.x + r || y > size.y + r) {
        continue;
      }
      ctx.moveTo(x + r, y);
      ctx.arc(x, y, r, 0, Math.PI * 2);
    }
    ctx.fill();
    ctx.stroke();
  }
}
