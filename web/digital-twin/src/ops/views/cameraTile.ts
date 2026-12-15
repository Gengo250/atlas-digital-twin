// One video tile of the camera console: one WebSocket to one source, its own quality and rate, the newest frame
// drawn letterboxed into the tile with that frame's own detections (never another frame's, never another
// source's). Raw frames (inference off) are drawn without boxes; a stale frame is dimmed and labelled with its
// age and its boxes are marked inactive.
import { PERCEPTION, wsUrl } from '../api';
import { alpha, DETECTION_COLOURS, PALETTE } from '../../theme/palette';
import { LABEL_PT, h, num } from '../ui';
import {
  CONNECTION_PT, INFERENCE_PT, frameAge, inferenceRan, isStale, letterbox, overlayState, parseFrame,
  type FrameHeader, type InferenceStateName,
} from '../cameraState';

export const COLOURS: Record<string, string> = DETECTION_COLOURS;

export interface TileOptions { quality: 'low' | 'medium' | 'high' | 'auto'; fps: number | null; inference: boolean }
export interface TileHooks {
  onFrame?: (tile: CameraTile) => void; onSelect?: (tile: CameraTile) => void; onExpand?: (tile: CameraTile) => void;
  onRemove?: (tile: CameraTile) => void; label: (sourceId: string) => string;
  /** Backend inference state of the source now (from the catalogue poll), to mark boxes of an older frame inactive. */
  inferenceNow: (sourceId: string) => InferenceStateName | null;
}

export class CameraTile {
  readonly el: HTMLElement;
  private readonly canvas: HTMLCanvasElement;
  private readonly g: CanvasRenderingContext2D;
  private readonly title: HTMLElement;
  private readonly badge: HTMLElement;
  private readonly message: HTMLElement;
  private socket: WebSocket | null = null;
  private retry: ReturnType<typeof setTimeout> | undefined;
  private timer: ReturnType<typeof setInterval> | undefined;
  private observer: ResizeObserver;
  frame: { header: FrameHeader; bitmap: ImageBitmap; received: number } | null = null;
  showBoxes = true;
  showDetails = true;
  closeReason = '';
  private drawn = '';

  constructor(readonly sourceId: string, private options: TileOptions, private readonly hooks: TileHooks) {
    this.canvas = h('canvas', { class: 'tile-canvas' });
    this.g = this.canvas.getContext('2d')!;
    this.title = h('b', { class: 'tile-title' }, hooks.label(sourceId));
    this.badge = h('span', { class: 'tile-badge' }, 'CONECTANDO');
    this.message = h('div', { class: 'tile-message' }, 'Conectando ao stream…');
    this.el = h('div', { class: 'tile', 'data-source': sourceId, tabindex: 0 },
      h('div', { class: 'tile-head' }, this.title, this.badge,
        h('span', { class: 'tile-actions' },
          h('button', { class: 'icon ghost', title: 'Expandir (uma câmera)', 'aria-label': 'Expandir', onclick: (e: Event) => { e.stopPropagation(); hooks.onExpand?.(this); } }, '⤢'),
          h('button', { class: 'icon ghost', title: 'Tela cheia', 'aria-label': 'Tela cheia', onclick: (e: Event) => { e.stopPropagation(); void this.fullscreen(); } }, '⛶'),
          hooks.onRemove ? h('button', { class: 'icon ghost', title: 'Remover da grade', 'aria-label': 'Remover', onclick: (e: Event) => { e.stopPropagation(); hooks.onRemove!(this); } }, '✕') : null)),
      h('div', { class: 'tile-body' }, this.canvas, this.message));
    this.el.onclick = () => hooks.onSelect?.(this);
    this.observer = new ResizeObserver(() => { this.drawn = ''; this.draw(); });
    this.observer.observe(this.el);
    this.timer = setInterval(() => this.draw(), 500);       // age labels and staleness advance without frames
    this.connect();
  }

  get header() { return this.frame?.header ?? null; }
  get inferenceDemand() { return this.options.inference; }

  /** New stream options (quality / rate / on-demand inference): reconnect only when they change. */
  setOptions(options: TileOptions) {
    if (options.quality === this.options.quality && options.fps === this.options.fps && options.inference === this.options.inference) return;
    this.options = options;
    this.reconnect();
  }

  reconnect() { this.close(); this.connect(); }

  private connect() {
    const q = new URLSearchParams({ source_id: this.sourceId, quality: this.options.quality });
    if (this.options.fps) q.set('fps', String(this.options.fps));
    if (this.options.inference) q.set('inference', 'on');
    const ws = this.socket = new WebSocket(wsUrl(PERCEPTION, `/ws/v1/perception?${q}`));
    ws.binaryType = 'arraybuffer';
    ws.onmessage = async event => {
      if (typeof event.data === 'string' || this.socket !== ws) return;
      try {
        const { header, jpeg } = parseFrame(event.data as ArrayBuffer);
        if (header.source_id !== this.sourceId) return;                 // never another source's frame
        const bitmap = await createImageBitmap(jpeg);
        if (this.socket !== ws) { bitmap.close(); return; }
        this.frame?.bitmap.close();
        this.frame = { header, bitmap, received: performance.now() / 1000 };
        this.closeReason = ''; this.drawn = '';
        this.draw();
        this.hooks.onFrame?.(this);
      } catch { /* malformed frame ignored */ }
    };
    ws.onclose = ev => {
      if (this.socket !== ws) return;
      this.socket = null;
      this.closeReason = ev.code === 4401 ? 'Sem permissão para ver câmeras (entre novamente).'
        : ev.code === 1008 ? `Fonte desconhecida pelo serviço de percepção: ${this.sourceId}` : 'Stream desconectado: tentando novamente…';
      this.drawn = ''; this.draw();
      if (ev.code !== 4401) this.retry = setTimeout(() => { if (!this.socket) this.connect(); }, 2000);
    };
  }

  private close() {
    clearTimeout(this.retry);
    if (this.socket) { this.socket.onclose = this.socket.onmessage = null; this.socket.close(); this.socket = null; }
  }

  private async fullscreen() {
    try { if (document.fullscreenElement === this.el) await document.exitFullscreen(); else await this.el.requestFullscreen(); }
    catch { /* not allowed (iframe / browser policy) */ }
  }

  setSelected(on: boolean) { this.el.classList.toggle('selected', on); }

  /** Frame age, staleness and overlay state of the newest frame (null without a frame). */
  view() {
    if (!this.frame) return null;
    const age = frameAge(this.frame.header, this.frame.received, performance.now() / 1000);
    const stale = isStale(this.frame.header, age);
    return { age, stale, overlay: overlayState(this.frame.header, stale, this.hooks.inferenceNow(this.sourceId)) };
  }

  draw() {
    const rect = this.canvas.getBoundingClientRect();
    const ratio = Math.min(devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.round(rect.width * ratio)), hgt = Math.max(1, Math.round(rect.height * ratio));
    const v = this.view();
    const f = this.frame;
    this.title.textContent = this.hooks.label(this.sourceId);
    // Badge: what this image is (processed by the model, raw video, stale), from the frame's own header.
    const badge = !f ? (this.closeReason ? 'DESCONECTADO' : 'CONECTANDO')
      : v!.stale ? `ÚLTIMO QUADRO HÁ ${num(v!.age, 0)} s`
      : inferenceRan(f.header) ? `INFERÊNCIA · ${num(f.header.inference?.fps ?? f.header.fps, 1)} FPS` : 'VÍDEO SEM INFERÊNCIA';
    this.badge.textContent = badge;
    this.badge.className = `tile-badge ${!f ? 'wait' : v!.stale ? 'stale' : inferenceRan(f.header) ? 'live' : 'raw'}`;
    const conn = f?.header.connection_status;
    this.message.textContent = !f ? (this.closeReason || 'Conectando ao stream…')
      : v!.stale && conn && conn !== 'online' ? `${CONNECTION_PT[conn] ?? conn}: imagem é a última recebida.` : '';
    this.message.hidden = !this.message.textContent;
    // What is on screen, from the drawn frame's own header (read by the browser tests and evidence reports).
    const ds = this.el.dataset;
    ds.frameSource = f?.header.source_id ?? ''; ds.frameId = f ? String(f.header.frame_id) : '';
    ds.ran = f ? String(inferenceRan(f.header)) : ''; ds.detections = f ? String(f.header.detections.length) : '';
    ds.stale = v ? String(v.stale) : ''; ds.overlay = v?.overlay ?? ''; ds.connection = f?.header.connection_status ?? '';
    ds.labels = f ? [...new Set(f.header.detections.map(d => d.label))].join(',') : '';
    const key = `${f?.header.frame_id}:${f?.header.mode}:${w}x${hgt}:${this.showBoxes}:${this.showDetails}:${v?.stale}:${v?.overlay}`;
    if (key === this.drawn) return;
    this.drawn = key;
    if (this.canvas.width !== w || this.canvas.height !== hgt) { this.canvas.width = w; this.canvas.height = hgt; }
    const g = this.g;
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.fillStyle = PALETTE.ground0; g.fillRect(0, 0, w, hgt);
    if (!f) return;
    const hd = f.header, t = letterbox(w, hgt, hd.width, hd.height);
    g.globalAlpha = v!.stale ? .5 : 1;
    g.drawImage(f.bitmap, t.x, t.y, hd.width * t.scale, hd.height * t.scale);   // the JPEG may be downscaled: drawn at the frame size
    g.globalAlpha = 1;
    if (this.showBoxes && v!.overlay !== 'none') {
      const inactive = v!.overlay === 'inactive';
      const fontPx = Math.max(10, Math.round(11 * ratio * Math.min(1.4, Math.max(.8, t.scale * 1.6))));
      g.font = `600 ${fontPx}px "DM Sans",system-ui,sans-serif`; g.lineWidth = Math.max(1.5, 2 * ratio * Math.min(1, t.scale * 1.5));
      for (const d of hd.detections) {
        const [x0, y0, x1, y1] = d.bbox_xyxy;
        const colour = inactive ? PALETTE.muted : COLOURS[d.label] ?? PALETTE.text;
        const x = t.x + x0 * t.scale, y = t.y + y0 * t.scale, bw = (x1 - x0) * t.scale, bh = (y1 - y0) * t.scale;
        g.strokeStyle = colour; g.setLineDash(inactive || d.world === null ? [6 * ratio, 4 * ratio] : []);
        g.strokeRect(x, y, bw, bh); g.setLineDash([]);
        let text = LABEL_PT[d.label] ?? d.label;
        if (this.showDetails) text += ` ${num(d.confidence * 100, 0)}%${d.track_id ? ` #${d.track_id.split(':').pop()}` : ''}`;
        const tw = g.measureText(text).width + 8, th = fontPx + 4;
        g.fillStyle = colour; g.fillRect(x, Math.max(0, y - th), tw, th);
        g.fillStyle = PALETTE.ground; g.fillText(text, x + 4, Math.max(th - 4, y - 4));
      }
    }
    // Footer: source, frame, time and what kind of image it is (always visible: evidence screenshots carry it).
    const foot = `${hd.label ?? hd.source_id} · ${hd.robot_id ?? hd.camera_id ?? ''} · quadro ${hd.frame_id} · t=${num(hd.stamp, 2)} s · ${hd.width}×${hd.height} · ${inferenceRan(hd) ? `${hd.model_name} ${hd.model} · ${hd.detections.length} detecções` : 'imagem sem inferência'}`;
    const fh = Math.round(18 * ratio);
    g.font = `500 ${Math.round(11 * ratio)}px "DM Sans",system-ui,sans-serif`;
    g.fillStyle = alpha(PALETTE.ground0, .78); g.fillRect(t.x, t.y + hd.height * t.scale - fh, Math.min(hd.width * t.scale, g.measureText(foot).width + 12), fh);
    g.fillStyle = PALETTE.text2; g.fillText(foot, t.x + 6, t.y + hd.height * t.scale - 5 * ratio);
    if (v!.stale) {
      const text = `Imagem desatualizada: último quadro há ${num(v!.age, 0)} s${v!.overlay === 'inactive' ? ' · detecções inativas' : ''}`;
      g.font = `700 ${Math.round(12 * ratio)}px "DM Sans",system-ui,sans-serif`;
      const tw = g.measureText(text).width + 16;
      g.fillStyle = alpha(PALETTE.warnSoft, .94); g.fillRect(t.x + 8 * ratio, t.y + 8 * ratio, tw, 22 * ratio);
      g.fillStyle = PALETTE.warnText; g.fillText(text, t.x + 16 * ratio, t.y + 23 * ratio);
    }
  }

  /** Text of the state for tests and the accessibility tree. */
  describe() {
    const f = this.frame, v = this.view();
    return { source: this.sourceId, frame: f?.header.frame_id ?? null, ran: f ? inferenceRan(f.header) : null, stale: v?.stale ?? null,
      detections: f?.header.detections.length ?? 0, inference: f?.header.inference ? INFERENCE_PT[f.header.inference.state] : null };
  }

  dispose() {
    this.close(); clearInterval(this.timer); this.observer.disconnect();
    this.frame?.bitmap.close(); this.frame = null; this.el.remove();
  }
}
