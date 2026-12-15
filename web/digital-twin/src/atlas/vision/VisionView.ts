// Computer-vision view of an AMR's onboard camera (LIVE): the frames the perception service
// (vision/scripts/serve_perception.py) actually processed, with that model's detections.
//
// Image and detections arrive in one message (uint32 LE header length, JSON header, JPEG), so a box
// is only ever drawn on the frame it was predicted for; nothing is drawn from scene coordinates or
// ground truth. Boxes are in the frame's pixel coordinates and scaled with the image to the onboard
// viewport, so they stay aligned at any canvas size. Frames of another robot are never shown.
//
// Phase 15: "Detecção de objetos" asks the service for inference on this robot's camera while the view is open
// (``inference=on``: works whatever the camera's persisted setting, ends with the view). The service may send raw
// frames (inference starting, paused by the scheduler, or switched off): those are shown as video without boxes,
// never as "no objects". Boxes carry class, confidence and track id; a stale frame dims and its boxes go inactive.
import type { Rect } from '../cameraPoses';
import type { FrameHeader, InferenceStateName } from '../../ops/cameraState';
import { alpha, DETECTION_COLOURS, PALETTE } from '../../theme/palette';

export interface Detection { class_id: number; label: string; confidence: number; bbox_xyxy: [number, number, number, number]; track_id?: string; track_state?: string }
export interface DetectionFrame extends Omit<FrameHeader, 'robot_id' | 'detections'> {
  robot_id: string; detections: Detection[];
}
interface Status {
  enabled: boolean; model: { id: string; run: string }; model_name: string; device: string; confidence_threshold: number;
  robots: Record<string, { fps: number; latency_ms_p50: number | null; latency_ms_p95: number | null; inference_ms_p50?: number | null; frames: number; dropped_stale: number;
    capture_errors: number; last_error: string | null; objects: number; age_s: number | null; inference?: InferenceStateName; source_id?: string }>;
}
const PILL: Record<InferenceStateName, string> = { disabled: 'DESLIGADA', starting: 'INICIANDO', running: 'EXECUTANDO', paused: 'PAUSADA', failed: 'FALHA' };

const COLOURS: Record<string, string> = DETECTION_COLOURS;
const STALE_SECONDS = 2.5;
const fmt = (v: number, d = 1) => v.toFixed(d).replace('.', ',');

/** Parse one service message; throws on anything that is not a well-formed frame. */
export function parseFrame(data: ArrayBuffer): { header: DetectionFrame; jpeg: Blob } {
  const length = new DataView(data).getUint32(0, true);
  const header = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, length))) as DetectionFrame;
  if (header.type !== 'detections' || typeof header.robot_id !== 'string' || !Number.isInteger(header.frame_id)
      || !(header.width > 0 && header.height > 0) || !Array.isArray(header.detections)) throw new Error('invalid perception frame');
  for (const d of header.detections) if (!Array.isArray(d.bbox_xyxy) || d.bbox_xyxy.length !== 4 || !d.bbox_xyxy.every(Number.isFinite)) throw new Error('invalid detection');
  return { header, jpeg: new Blob([new Uint8Array(data, 4 + length)], { type: 'image/jpeg' }) };
}

/** Image → viewport transform: the frame letterboxed into the viewport with its own aspect ratio. */
export function frameTransform(viewport: Rect, width: number, height: number) {
  const scale = Math.min(viewport.width / width, viewport.height / height);
  return { scale, x: viewport.x + (viewport.width - width * scale) / 2, y: viewport.y + (viewport.height - height * scale) / 2 };
}

export class VisionView {
  readonly panel: HTMLElement;
  private readonly canvas: HTMLCanvasElement;
  private readonly ctx: CanvasRenderingContext2D;
  private socket: WebSocket | null = null;
  private robot: string | null = null;
  /** Newest processed frame of ``robot`` and the socket it came from (frame ids restart per connection). */
  private frame: { header: DetectionFrame; bitmap: ImageBitmap; received: number; socket: WebSocket } | null = null;
  private status: Status | null = null;
  private statusError = '';
  private poll: ReturnType<typeof setInterval> | undefined;
  private retry: ReturnType<typeof setTimeout> | undefined;
  private drawn = '';
  enabled = false;
  showBoxes = true;
  showConfidence = false;

  constructor(readonly api: string, parent: HTMLElement) {
    this.canvas = document.createElement('canvas'); this.canvas.className = 'vision-overlay'; this.canvas.hidden = true;
    parent.appendChild(this.canvas);
    this.ctx = this.canvas.getContext('2d')!;
    this.panel = document.createElement('div'); this.panel.className = 'vision-panel'; this.panel.hidden = true;
    this.panel.innerHTML = `<div class="hudtitle">VISÃO COMPUTACIONAL <span class="small-pill" data-v="pill">DESLIGADA</span></div>
      <label class="vrow"><input type="checkbox" data-v="enable"> Detecção de objetos</label>
      <label class="vrow"><input type="checkbox" data-v="boxes" checked> Caixas delimitadoras</label>
      <label class="vrow"><input type="checkbox" data-v="confidence"> Mostrar confiança</label>
      <div class="vrow vslider">Limiar de confiança <b data-v="thr">—</b><input type="range" min="0.05" max="0.95" step="0.05" data-v="threshold"></div>
      <div class="vmeta" data-v="meta">Modelo: —</div>`;
    parent.appendChild(this.panel);
    const q = <T extends HTMLElement>(k: string) => this.panel.querySelector<T>(`[data-v="${k}"]`)!;
    q<HTMLInputElement>('enable').onchange = e => this.setEnabled((e.target as HTMLInputElement).checked);
    q<HTMLInputElement>('boxes').onchange = e => { this.showBoxes = (e.target as HTMLInputElement).checked; this.drawn = ''; };
    q<HTMLInputElement>('confidence').onchange = e => { this.showConfidence = (e.target as HTMLInputElement).checked; this.drawn = ''; };
    q<HTMLInputElement>('threshold').onchange = e => void this.setThreshold(Number((e.target as HTMLInputElement).value));
  }

  /** Robot whose onboard camera is on screen (null: no onboard view → panel and stream off). */
  setRobot(robot: string | null) {
    if (robot === this.robot) return;
    // Previous robot: stream closed, its image and boxes released before the next robot connects.
    this.close(); this.clearFrame(); this.robot = robot;
    this.panel.hidden = robot === null;
    if (robot && this.enabled) this.open();
  }
  setEnabled(on: boolean) {
    this.enabled = on; this.close(); this.clearFrame();
    if (on && this.robot) this.open();
    if (on) { void this.refresh(); this.poll = setInterval(() => void this.refresh(), 2000); } else clearInterval(this.poll);
  }
  private open() {
    const robot = this.robot!;
    // Phase 7 contract (robot_id → that AMR's onboard camera) plus the Phase 15 on-demand inference request.
    const socket = new WebSocket(`${this.api.replace(/^http/, 'ws')}/ws/v1/perception?robot_id=${encodeURIComponent(robot)}&quality=auto&inference=on`);
    socket.binaryType = 'arraybuffer'; this.socket = socket;
    socket.onmessage = async event => {
      try {
        const { header, jpeg } = parseFrame(event.data as ArrayBuffer);
        if (header.robot_id !== this.robot || socket !== this.socket) return;      // never another robot's frame
        const newer = () => !this.frame || this.frame.socket !== socket || header.frame_id > this.frame.header.frame_id;
        if (!newer()) return;                                                       // never go back in time
        const bitmap = await createImageBitmap(jpeg);
        if (header.robot_id !== this.robot || socket !== this.socket || !newer()) { bitmap.close(); return; }
        this.frame?.bitmap.close();
        this.frame = { header, bitmap, received: performance.now() / 1000 - (header.replayed ? header.replay_age_s ?? 0 : 0), socket }; this.drawn = '';
      } catch (error) { this.statusError = `Quadro inválido: ${(error as Error).message}`; }
    };
    socket.onclose = () => { if (socket === this.socket && this.enabled) { this.socket = null; this.retry = setTimeout(() => { if (this.enabled && this.robot && !this.socket) this.open(); }, 1500); } };
  }
  private close() {
    clearTimeout(this.retry);
    if (this.socket) { this.socket.onclose = this.socket.onmessage = null; this.socket.close(); this.socket = null; }
  }
  /** Drop the displayed frame: its bitmap is released and the overlay emptied and hidden. */
  private clearFrame() {
    this.frame?.bitmap.close(); this.frame = null; this.drawn = '';
    this.ctx.setTransform(1, 0, 0, 1, 0, 0); this.ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);
    this.canvas.hidden = true;
  }
  private async refresh() {
    try {
      const response = await fetch(`${this.api}/api/v1/perception/status`, { signal: AbortSignal.timeout(3000), credentials: 'include' });
      if (!response.ok) throw new Error(String(response.status));
      this.status = await response.json() as Status; this.statusError = '';
    } catch { this.status = null; this.statusError = 'Serviço de percepção indisponível (vision/scripts/serve_perception.py)'; }
  }
  private async setThreshold(value: number) {
    try {
      const response = await fetch(`${this.api}/api/v1/perception/config`, { method: 'POST', credentials: 'include', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ confidence_threshold: value }), signal: AbortSignal.timeout(3000) });
      if (!response.ok) throw new Error(String(response.status));
      this.status = await response.json() as Status;
    } catch { this.statusError = 'Limiar não aplicado: serviço indisponível'; }
  }

  /** Panel text and overlay for this rendered frame; ``viewport``: the onboard viewport in CSS px;
   * ``simTime``: simulation time the scene is drawn at (a frame much older than it is stale, even if
   * it just arrived: the service replays its last frame to a new connection). */
  update(viewport: Rect | null, simTime: number | null = null) {
    if (!this.robot) { this.canvas.hidden = true; return; }
    // Panel at the top right of the onboard viewport (the view's HUD sits at its top left). Its text
    // is refreshed even while the view blends (no viewport yet), so it names the new robot at once.
    if (viewport) {
      const left = `${Math.max(viewport.x + 12, viewport.x + viewport.width - 302)}px`, top = `${viewport.y + 12}px`;
      if (this.panel.style.left !== left || this.panel.style.top !== top) Object.assign(this.panel.style, { left, top });
    }
    const q = <T extends HTMLElement>(k: string) => this.panel.querySelector<T>(`[data-v="${k}"]`)!;
    const now = performance.now() / 1000, f = this.frame, robot = this.status?.robots[this.robot];
    const age = f ? Math.max(now - f.received, simTime === null ? 0 : simTime - f.header.stamp) : null, stale = age !== null && age > STALE_SECONDS;
    const ran = !!f && (f.header.inference ? f.header.inference.ran : true);
    const state = f?.header.inference?.state ?? robot?.inference ?? null;
    const pill = !this.enabled ? 'DESLIGADA' : this.statusError ? 'INDISPONÍVEL' : !f ? 'AGUARDANDO' : stale ? 'DESATUALIZADA'
      : ran ? 'EXECUTANDO' : state && state !== 'running' ? PILL[state] : 'VÍDEO SEM INFERÊNCIA';
    q('pill').textContent = pill;
    // What is on screen, from the drawn frame's own header (browser tests and evidence reports).
    Object.assign(this.panel.dataset, { robot: this.robot, frameSource: f?.header.source_id ?? '', frameRobot: f?.header.robot_id ?? '',
      frameId: f ? String(f.header.frame_id) : '', ran: f ? String(ran) : '', stale: f ? String(stale) : '',
      detections: f ? String(f.header.detections.length) : '', labels: f ? [...new Set(f.header.detections.map(d => d.label))].join(',') : '' });
    q<HTMLInputElement>('enable').checked = this.enabled;
    const threshold = this.status?.confidence_threshold ?? f?.header.confidence_threshold;
    if (threshold !== undefined) { q('thr').textContent = fmt(threshold, 2); const slider = q<HTMLInputElement>('threshold'); if (document.activeElement !== slider) slider.value = String(threshold); }
    const meta: string[] = [];
    meta.push(`Modelo: <b>${f?.header.model_name ?? this.status?.model_name ?? 'YOLO26n'}</b> · ${f?.header.model ?? this.status?.model.id ?? '—'}`);
    meta.push(`Robô: <b>${this.robot}</b>${f ? ` · ${f.header.source_id ?? ''} · quadro ${f.header.frame_id} · t<sub>sim</sub> ${fmt(f.header.stamp, 2)} s` : ''}`);
    if (this.enabled) {
      const conn = f?.header.connection_status;
      meta.push(`Câmera: <b>${conn === 'online' ? 'online' : conn ?? '—'}</b> · inferência <b>${ran && !stale ? 'em execução' : state === 'paused' ? 'pausada' : state === 'starting' ? 'iniciando' : state === 'failed' ? 'com falha' : ran ? 'sem quadros recentes' : 'sem inferência neste quadro'}</b>${f?.header.inference?.reason ? ` (${f.header.inference.reason})` : ''}`);
      meta.push(`FPS de inferência: <b>${ran && !stale ? fmt(f!.header.inference?.fps ?? f!.header.fps) : '—'}</b> · dispositivo ${f?.header.device ?? this.status?.device ?? '—'}`);
      meta.push(`Latência: inferência <b>${ran && f ? `${fmt(f.header.timing_ms.model_total ?? 0, 0)} ms` : '—'}</b> · ponta a ponta <b>${f ? `${fmt(f.header.timing_ms.end_to_end ?? 0, 0)} ms` : '—'}</b>${robot?.latency_ms_p95 ? ` (p95 ${fmt(robot.latency_ms_p95, 0)} ms)` : ''}`);
      meta.push(`Objetos detectados: <b>${ran && f ? f.header.detections.length : '—'}</b>${ran && f && f.header.detections.length ? ' · ' + summary(f.header.detections) : ''}`);
      if (robot?.last_error) meta.push(`<span class="vwarn">${robot.last_error}</span>`);
      if (this.statusError) meta.push(`<span class="vwarn">${this.statusError}</span>`);
      if (stale) meta.push(`<span class="vwarn">Último quadro processado há ${fmt(age!, 1)} s: imagem desatualizada</span>`);
    } else meta.push('Ative a detecção para ver as imagens processadas pelo modelo e suas detecções.');
    const html = meta.join('<br>');
    if (q('meta').innerHTML !== html) q('meta').innerHTML = html;
    // ----------------------------------------------------------------- overlay (processed frame + its boxes)
    const show = this.enabled && !!f && !!viewport;
    this.canvas.hidden = !show;
    if (!show || !viewport) return;
    const ratio = Math.min(devicePixelRatio || 1, 2);
    const key = `${f!.header.frame_id}:${f!.header.mode}:${viewport.x}:${viewport.y}:${viewport.width}:${viewport.height}:${ratio}:${this.showBoxes}:${this.showConfidence}:${stale}`;
    if (key === this.drawn) return;
    this.drawn = key;
    Object.assign(this.canvas.style, { left: `${viewport.x}px`, top: `${viewport.y}px`, width: `${viewport.width}px`, height: `${viewport.height}px` });
    this.canvas.width = Math.round(viewport.width * ratio); this.canvas.height = Math.round(viewport.height * ratio);
    const ctx = this.ctx, h = f!.header, local = { x: 0, y: 0, width: viewport.width, height: viewport.height };
    const t = frameTransform(local, h.width, h.height);
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.fillStyle = PALETTE.ground0; ctx.fillRect(0, 0, viewport.width, viewport.height);
    ctx.globalAlpha = stale ? .55 : 1;
    ctx.drawImage(f!.bitmap, t.x, t.y, h.width * t.scale, h.height * t.scale);
    ctx.globalAlpha = 1;
    if (this.showBoxes && ran) {
      ctx.font = '600 12px "DM Sans", system-ui, sans-serif'; ctx.lineWidth = 2;
      for (const d of h.detections) {
        const [x0, y0, x1, y1] = d.bbox_xyxy, colour = stale ? PALETTE.muted : COLOURS[d.label] ?? PALETTE.text;
        const x = t.x + x0 * t.scale, y = t.y + y0 * t.scale, w = (x1 - x0) * t.scale, hh = (y1 - y0) * t.scale;
        ctx.strokeStyle = colour; ctx.setLineDash(stale ? [6, 4] : []); ctx.strokeRect(x, y, w, hh); ctx.setLineDash([]);
        const text = this.showConfidence ? `${d.label} ${fmt(d.confidence, 2)}${d.track_id ? ` #${d.track_id.split(':').pop()}` : ''}` : d.label;
        const tw = ctx.measureText(text).width + 8, ty = y > 16 ? y - 16 : y;
        ctx.fillStyle = colour; ctx.fillRect(x - 1, ty, tw, 16); ctx.fillStyle = PALETTE.ground; ctx.fillText(text, x + 3, ty + 12);
      }
    }
    ctx.font = '500 11px "DM Sans", system-ui, sans-serif';
    const foot = `${h.robot_id} · quadro ${h.frame_id} · ${h.width}×${h.height} · ${ran ? `imagem processada pelo modelo · ${h.detections.length} detecções` : 'vídeo sem inferência'}${stale ? ' · DESATUALIZADA' : ''}`;
    ctx.fillStyle = alpha(PALETTE.ground0, .78); ctx.fillRect(t.x, t.y + h.height * t.scale - 20, Math.min(h.width * t.scale, ctx.measureText(foot).width + 12), 20);
    ctx.fillStyle = PALETTE.text2;
    ctx.fillText(foot, t.x + 6, t.y + h.height * t.scale - 6);
  }

  dispose() { this.setEnabled(false); this.close(); this.clearFrame(); }
}

function summary(detections: Detection[]) {
  const counts = new Map<string, number>();
  for (const d of detections) counts.set(d.label, (counts.get(d.label) ?? 0) + 1);
  return [...counts].map(([k, v]) => `${v} ${k}`).join(', ');
}
