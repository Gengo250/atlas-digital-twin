// Top-down campus map of the operations console (live operation and replay). It draws what the
// Gateway reports: monitored zones coloured by occupancy state, graph connections (restricted ones
// highlighted with their source), entities, obstacles, objects estimated by the cameras (with their
// uncertainty) and mission paths. It never computes positions of its own.

import { alpha, PALETTE } from '../theme/palette';

export interface ZoneShape { id: string; kind: string; polygon: [number, number][]; capacity: number | null; width: number | null; parent: string | null }
export interface ConnectionShape { id: string; path: [number, number][] }
export interface MapEntity { id: string; type: string; x: number; y: number; yaw: number; state?: string; battery?: number | null }
export interface MapObstacle { id: string; kind: string; x: number; y: number; yaw: number; length: number; width: number }
export interface MapObject { id: string; class_name: string; x: number; y: number; sigma_m: number; blocking: boolean }
export interface MapRestriction { connection: string; source: string; status: string }
export interface MapMission { robot_id: string; path: [number, number][]; previous?: [number, number][] }
export interface MapFrame {
  entities: MapEntity[]; obstacles: MapObstacle[]; objects: MapObject[]; zones: Record<string, string>;
  restrictions: MapRestriction[]; missions: MapMission[]; cameras?: { id: string; x: number; y: number; yaw: number }[];
}

export const ZONE_COLOURS: Record<string, string> = {
  FREE: alpha(PALETTE.ok, .16), OCCUPIED: alpha(PALETTE.warn, .42), TEMPORARILY_BLOCKED: alpha(PALETTE.caution, .5),
  BLOCKED: alpha(PALETTE.alarm, .55), STALE: alpha(PALETTE.muted, .35), UNKNOWN: 'rgba(0,0,0,0)',
};
export const SOURCE_COLOURS: Record<string, string> = {
  SIMULATION_OBSTACLE: PALETTE.warn, VISUAL_OCCUPANCY: PALETTE.alarm, MANUAL_RESTRICTION: PALETTE.accent, TEMPORARY_TRAFFIC: PALETTE.text2, STATIC_MAP: PALETTE.muted,
};
const ENTITY_COLOURS: Record<string, string> = { amr: PALETTE.worldAmr, forklift: PALETTE.worldForklift, human: PALETTE.worldWorker };
const BOUNDS = { x0: -75, x1: 75, y0: -56, y1: 56 };
/** Width / height of the drawn world area: a container sized to it shows the map without letterboxing. */
export const MAP_ASPECT = (BOUNDS.x1 - BOUNDS.x0) / (BOUNDS.y1 - BOUNDS.y0);

export class CampusMap {
  readonly canvas: HTMLCanvasElement;
  private readonly ctx: CanvasRenderingContext2D;
  private zones: ZoneShape[] = [];
  private connections: ConnectionShape[] = [];
  private frame: MapFrame | null = null;
  private scale = 1; private ox = 0; private oy = 0;
  selected: string | null = null;
  onPick: ((id: string, kind: 'entity' | 'connection' | 'zone') => void) | null = null;

  /** With `fit`, the canvas sits in a `.map-stage` box that takes the space the layout gives it, and is
   * sized to the largest MAP_ASPECT rectangle that fits there (centred): the map is never clipped or
   * distorted, and its size follows the stage, never the other way round. Without it the canvas fills
   * its parent as laid out by CSS (replay). */
  constructor(parent: HTMLElement, opts: { fit?: boolean } = {}) {
    this.canvas = document.createElement('canvas');
    this.canvas.className = 'campus-map';
    if (opts.fit) {
      const stage = parent.appendChild(document.createElement('div'));
      stage.className = 'map-stage';
      stage.appendChild(this.canvas);
      new ResizeObserver(() => this.fitTo(stage)).observe(stage);
    } else parent.appendChild(this.canvas);
    this.ctx = this.canvas.getContext('2d')!;
    new ResizeObserver(() => this.draw()).observe(this.canvas);
    this.canvas.addEventListener('click', e => this.pick(e));
  }

  private fitTo(stage: HTMLElement) {
    const sw = stage.clientWidth, sh = stage.clientHeight;
    if (!sw || !sh) return;
    const w = Math.floor(Math.min(sw, sh * MAP_ASPECT)), h = Math.floor(w / MAP_ASPECT);
    this.canvas.style.width = `${w}px`; this.canvas.style.height = `${h}px`;
  }

  setGeometry(zones: ZoneShape[], connections: ConnectionShape[]) { this.zones = zones; this.connections = connections; this.draw(); }
  setFrame(frame: MapFrame | null) { this.frame = frame; this.draw(); }

  private toPx(x: number, y: number): [number, number] { return [this.ox + x * this.scale, this.oy - y * this.scale]; }
  private toWorld(px: number, py: number): [number, number] { return [(px - this.ox) / this.scale, (this.oy - py) / this.scale]; }

  private pick(e: MouseEvent) {
    if (!this.onPick || !this.frame) return;
    const r = this.canvas.getBoundingClientRect();
    const [x, y] = this.toWorld(e.clientX - r.left, e.clientY - r.top);
    const ent = this.frame.entities.find(en => Math.hypot(en.x - x, en.y - y) < 1.6);
    if (ent) { this.onPick(ent.id, 'entity'); return; }
    let best: [string, number] | null = null;
    for (const c of this.connections) {
      for (let i = 1; i < c.path.length; i++) {
        const d = segDist(x, y, c.path[i - 1]!, c.path[i]!);
        if (d < 1.2 && (!best || d < best[1])) best = [c.id, d];
      }
    }
    if (best) this.onPick(best[0], 'connection');
  }

  draw() {
    const c = this.canvas, ctx = this.ctx, dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = PALETTE.ground0; ctx.fillRect(0, 0, w, h);
    this.scale = Math.min(w / (BOUNDS.x1 - BOUNDS.x0), h / (BOUNDS.y1 - BOUNDS.y0));
    this.ox = w / 2 - (BOUNDS.x0 + BOUNDS.x1) / 2 * this.scale;
    this.oy = h / 2 + (BOUNDS.y0 + BOUNDS.y1) / 2 * this.scale;
    const f = this.frame;
    // building outline
    ctx.strokeStyle = PALETTE.lineStrong; ctx.lineWidth = 1;
    const [bx0, by0] = this.toPx(-73, 54), [bx1, by1] = this.toPx(73, -54);
    ctx.strokeRect(bx0, by0, bx1 - bx0, by1 - by0);
    // zones
    for (const z of this.zones) {
      const state = f?.zones[z.id] ?? 'UNKNOWN';
      ctx.beginPath();
      z.polygon.forEach(([x, y], i) => { const [px, py] = this.toPx(x, y); if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py); });
      ctx.closePath();
      ctx.fillStyle = ZONE_COLOURS[state] ?? 'rgba(0,0,0,0)'; ctx.fill();
      ctx.strokeStyle = state === 'UNKNOWN' ? alpha(PALETTE.text2, .08) : alpha(PALETTE.text2, .24); ctx.stroke();
    }
    // graph connections
    const restricted = new Map<string, string>();
    for (const r of f?.restrictions ?? []) if (r.status === 'ACTIVE' || r.status === 'PENDING') restricted.set(r.connection, restricted.get(r.connection) ?? r.source);
    for (const con of this.connections) {
      const source = restricted.get(con.id);
      ctx.strokeStyle = source ? SOURCE_COLOURS[source] ?? PALETTE.alarm : alpha(PALETTE.control, .45);
      ctx.lineWidth = source ? 3 : 1;
      ctx.setLineDash(source === 'MANUAL_RESTRICTION' ? [6, 4] : []);
      this.polyline(con.path);
    }
    ctx.setLineDash([]);
    if (!f) return;
    // mission paths
    for (const m of f.missions) {
      if (m.previous?.length) { ctx.strokeStyle = 'rgba(255,255,255,.25)'; ctx.lineWidth = 1.5; ctx.setLineDash([3, 4]); this.polyline(m.previous); ctx.setLineDash([]); }
      ctx.strokeStyle = m.robot_id === this.selected ? PALETTE.accentText : alpha(PALETTE.accent, .8); ctx.lineWidth = 2; this.polyline(m.path);
    }
    // obstacles
    for (const o of f.obstacles) {
      const cs = Math.cos(o.yaw), sn = Math.sin(o.yaw), hl = o.length / 2, hw = o.width / 2;
      ctx.beginPath();
      ([[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]] as [number, number][]).forEach(([a, b], i) => {
        const [px, py] = this.toPx(o.x + a * cs - b * sn, o.y + a * sn + b * cs); if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py);
      });
      ctx.closePath(); ctx.fillStyle = PALETTE.worldPallet; ctx.fill();
    }
    // camera-estimated objects (estimate + 1-sigma circle)
    for (const o of f.objects) {
      const [px, py] = this.toPx(o.x, o.y);
      ctx.beginPath(); ctx.arc(px, py, Math.max(2, o.sigma_m * this.scale), 0, Math.PI * 2);
      ctx.strokeStyle = o.blocking ? PALETTE.alarm : PALETTE.accentText; ctx.lineWidth = 1.5; ctx.stroke();
      ctx.fillStyle = o.blocking ? PALETTE.alarm : PALETTE.accentText; ctx.fillRect(px - 2, py - 2, 4, 4);
    }
    // cameras
    for (const cam of f.cameras ?? []) {
      const [px, py] = this.toPx(cam.x, cam.y);
      ctx.fillStyle = PALETTE.accentText; ctx.beginPath(); ctx.moveTo(px, py);
      ctx.arc(px, py, 9, -cam.yaw - .4, -cam.yaw + .4); ctx.closePath(); ctx.globalAlpha = .5; ctx.fill(); ctx.globalAlpha = 1;
    }
    // entities
    for (const e of f.entities) {
      const [px, py] = this.toPx(e.x, e.y);
      const r = e.type === 'human' ? 3 : e.type === 'forklift' ? 5 : 4.5;
      const colour = ENTITY_COLOURS[e.type] ?? PALETTE.text2;
      ctx.fillStyle = colour;
      ctx.beginPath(); ctx.arc(px, py, r, 0, Math.PI * 2); ctx.fill();
      if (e.type !== 'human') {
        ctx.strokeStyle = colour; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(px, py);
        ctx.lineTo(px + Math.cos(e.yaw) * (r + 5), py - Math.sin(e.yaw) * (r + 5)); ctx.stroke();
      }
      if (e.type === 'amr') {
        ctx.font = '600 10px "DM Sans",system-ui,sans-serif'; ctx.fillStyle = e.id === this.selected ? PALETTE.text : PALETTE.text2;
        // The label goes to the left of the marker when it would run past the canvas edge (marker unchanged).
        const label = e.id.replace('amr_', 'AMR-'), lw = ctx.measureText(label).width;
        ctx.fillText(label, px + 7 + lw > w ? px - 7 - lw : px + 7, py - 6 < 10 ? py + 14 : py - 6);
      }
      if (e.id === this.selected) { ctx.strokeStyle = PALETTE.text; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(px, py, r + 4, 0, Math.PI * 2); ctx.stroke(); }
    }
  }

  private polyline(path: [number, number][]) {
    if (path.length < 2) return;
    const ctx = this.ctx;
    ctx.beginPath();
    path.forEach(([x, y], i) => { const [px, py] = this.toPx(x, y); if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py); });
    ctx.stroke();
  }
}

function segDist(x: number, y: number, a: [number, number], b: [number, number]) {
  const dx = b[0] - a[0], dy = b[1] - a[1], l = dx * dx + dy * dy;
  const t = l ? Math.max(0, Math.min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / l)) : 0;
  return Math.hypot(x - a[0] - t * dx, y - a[1] - t * dy);
}
