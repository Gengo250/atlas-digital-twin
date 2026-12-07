// Computer-vision view: the frames the perception service processed for one source (fixed industrial
// camera, AMR onboard camera or a physical source), with that frame's detections, track ids, world
// estimates (or the reason a detection was not projected) and the source's calibration and health.
// Image and detections arrive in the same message: a box is only ever drawn on its own frame.
import { PERCEPTION, get, post, wsUrl } from '../api';
import type { Context } from '../main';
import { LABEL_PT, chip, h, num, toast } from '../ui';

interface Det {
  label: string; confidence: number; bbox_xyxy: [number, number, number, number]; track_id?: string; track_state?: string;
  world?: { x: number; y: number; sigma_m: number; distance_m: number } | null; rejected?: string;
}
interface Header {
  type: string; source_id: string; source_kind: string; frame_id: number; stamp: number; clock: string; width: number; height: number;
  model: string; model_name: string; confidence_threshold: number; device: string; detections: Det[];
  calibration: { version: string | null; valid: boolean; reason: string | null } | null; rejected: Record<string, number>;
  coverage_zones: number; timing_ms: Record<string, number>; state_age_ms: number | null;
}
interface SourceStatus {
  id: string; kind: string; label: string; robot_id: string | null; camera_id: string | null; enabled: boolean; status: string; last_error: string | null;
  processing: { fps: number; latency_ms_p50: number | null; latency_ms_p95: number | null; inference_ms_p50: number | null; frames: number; objects: number; rejected: Record<string, number> };
  calibration: { version: string | null; valid: boolean; reason: string | null } | null; url?: string; path?: string;
}

const COLOURS: Record<string, string> = { person: '#ff6b6b', forklift: '#ffc14d', amr: '#5bf0d3', pallet: '#e8a35a', box: '#d78cff', cone: '#ff8a3d' };
const REJECT_PT: Record<string, string> = {
  calibration_invalid: 'sem calibração válida', truncated: 'cortado na borda', occluded: 'ocluído', no_ground: 'sem contato com o piso',
  out_of_range: 'fora do alcance', uncertain: 'incerteza alta', outside_area: 'fora da área monitorada',
};
const KIND_PT: Record<string, string> = { sim_fixed: 'Câmera fixa (simulada)', sim_onboard: 'Câmera do AMR (simulada)', file: 'Vídeo gravado', usb: 'Câmera USB', rtsp: 'Stream RTSP', http: 'Stream HTTP' };

export function parseFrame(data: ArrayBuffer): { header: Header; jpeg: Blob } {
  const length = new DataView(data).getUint32(0, true);
  const header = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, length))) as Header;
  if (header.type !== 'detections' || !(header.width > 0 && header.height > 0) || !Array.isArray(header.detections)) throw new Error('quadro inválido');
  return { header, jpeg: new Blob([new Uint8Array(data, 4 + length)], { type: 'image/jpeg' }) };
}

export function mountCameras(root: HTMLElement, ctx: Context) {
  const list = h('div', { class: 'source-list' });
  const canvas = h('canvas', { class: 'camera-canvas' });
  const g = canvas.getContext('2d')!;
  const info = h('div', { class: 'camera-info' });
  const dets = h('div', { class: 'det-list' });
  const boxes = h('input', { type: 'checkbox', checked: true });
  const conf = h('input', { type: 'checkbox', checked: true });
  const banner = h('div', { class: 'camera-banner' }, 'Selecione uma fonte.');
  root.append(h('div', { class: 'cameras' },
    h('aside', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Fontes de vídeo')), list,
      h('p', { class: 'muted small' }, 'Câmeras simuladas são renderizadas pelo gêmeo a partir do estado do motor; não são imagens reais.')),
    h('section', { class: 'panel camera-main' },
      h('div', { class: 'panel-head' }, h('h2', { id: 'cam-title' }, 'Câmera'),
        h('label', { class: 'inline' }, boxes, ' caixas'), h('label', { class: 'inline' }, conf, ' confiança e trilha')),
      banner, h('div', { class: 'canvas-wrap' }, canvas)),
    h('aside', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Detalhes')), info, h('h3', {}, 'Detecções do quadro'), dets)));

  let sources: SourceStatus[] = [];
  let current: string | null = null;
  let socket: WebSocket | null = null;
  let frame: { header: Header; bitmap: ImageBitmap; at: number } | null = null;
  let retry: ReturnType<typeof setTimeout> | undefined;

  async function loadSources() {
    try {
      sources = await get<SourceStatus[]>('/api/v1/perception/sources', PERCEPTION);
      banner.hidden = !!current;
    } catch (e) {
      banner.hidden = false;
      banner.textContent = `Serviço de percepção indisponível: ${(e as Error).message}`;
      sources = [];
    }
    list.replaceChildren(...sources.map(s => h('div', { class: `source ${s.id === current ? 'active' : ''}` },
      h('button', { class: 'source-pick', onclick: () => open(s.id) },
        h('b', {}, s.label || s.id), h('small', {}, `${KIND_PT[s.kind] ?? s.kind} · ${s.id}`),
        h('span', { class: 'source-meta' }, chip(s.enabled ? s.status : 'disabled'),
          h('span', { class: 'muted small' }, ` ${num(s.processing.fps, 1)} FPS · calibração ${s.calibration ? (s.calibration.valid ? 'válida' : 'inválida') : '—'}`))),
      ctx.can('perception.config') ? h('button', { class: 'small ghost', onclick: () => toggle(s) }, s.enabled ? 'Desativar' : 'Ativar') : null)));
    if (!current && sources.length) open((sources.find(s => s.kind === 'sim_fixed' && s.enabled) ?? sources[0]!).id);
    else renderInfo();
  }

  async function toggle(s: SourceStatus) {
    try { await post(`/api/v1/perception/sources/${encodeURIComponent(s.id)}/${s.enabled ? 'disable' : 'enable'}`, {}, PERCEPTION); toast(`Fonte ${s.id} ${s.enabled ? 'desativada' : 'ativada'}.`, 'ok'); void loadSources(); }
    catch (e) { toast((e as Error).message, 'error'); }
  }

  function open(id: string) {
    if (current === id && socket) return;
    current = id; frame = null;
    socket?.close(); clearTimeout(retry);
    document.getElementById('cam-title')!.textContent = sources.find(s => s.id === id)?.label ?? id;
    connect();
    void loadSources();
  }

  function connect() {
    if (!current) return;
    const id = current;
    const ws = socket = new WebSocket(wsUrl(PERCEPTION, `/ws/v1/perception?source_id=${encodeURIComponent(id)}`));
    ws.binaryType = 'arraybuffer';
    banner.hidden = false; banner.textContent = 'Conectando ao stream…';
    ws.onmessage = async event => {
      if (typeof event.data === 'string' || socket !== ws) return;
      try {
        const { header, jpeg } = parseFrame(event.data as ArrayBuffer);
        if (header.source_id !== id) return;
        const bitmap = await createImageBitmap(jpeg);
        frame?.bitmap.close();
        frame = { header, bitmap, at: performance.now() };
        banner.hidden = true;
        draw(); renderDetections(); renderInfo();
      } catch { /* malformed frame ignored */ }
    };
    ws.onclose = ev => {
      if (socket !== ws) return;
      banner.hidden = false;
      banner.textContent = ev.code === 4401 ? 'Sem permissão para ver câmeras.' : 'Stream desconectado: tentando novamente…';
      if (ev.code !== 4401) retry = setTimeout(connect, 2000);
    };
  }

  function draw() {
    if (!frame) return;
    const { header: hd, bitmap } = frame;
    canvas.width = hd.width; canvas.height = hd.height;
    g.drawImage(bitmap, 0, 0);
    if (!boxes.checked) return;
    const lw = Math.max(2, hd.width / 640);
    g.font = `600 ${Math.round(12 * lw / 2 + 8)}px "DM Sans",system-ui,sans-serif`;
    for (const d of hd.detections) {
      const [x0, y0, x1, y1] = d.bbox_xyxy;
      const colour = COLOURS[d.label] ?? '#fff';
      g.strokeStyle = colour; g.lineWidth = lw; g.setLineDash(d.world ? [] : [6, 4]);
      g.strokeRect(x0, y0, x1 - x0, y1 - y0);
      g.setLineDash([]);
      let text = LABEL_PT[d.label] ?? d.label;
      if (conf.checked) text += ` ${num(d.confidence * 100, 0)}%${d.track_id ? ` #${d.track_id.split(':').pop()}` : ''}`;
      const tw = g.measureText(text).width + 8, th = Math.round(12 * lw / 2 + 12);
      g.fillStyle = colour; g.fillRect(x0, Math.max(0, y0 - th), tw, th);
      g.fillStyle = '#081018'; g.fillText(text, x0 + 4, Math.max(th - 4, y0 - 4));
    }
  }

  function renderDetections() {
    if (!frame) return;
    const ds = frame.header.detections;
    dets.replaceChildren(ds.length ? h('ul', { class: 'det-items' }, ...ds.map(d => h('li', {},
      h('i', { class: 'dot', style: `background:${COLOURS[d.label] ?? '#fff'}` }),
      h('b', {}, LABEL_PT[d.label] ?? d.label), ` ${num(d.confidence * 100, 0)}%`,
      d.track_id ? h('span', { class: 'muted small' }, ` · trilha ${d.track_id.split(':').pop()} (${d.track_state === 'confirmed' ? 'confirmada' : d.track_state === 'tentative' ? 'provisória' : d.track_state})`) : null,
      h('div', { class: 'muted small' }, d.world ? `posição estimada (${num(d.world.x, 2)}, ${num(d.world.y, 2)}) m ± ${num(d.world.sigma_m, 2)} m · ${num(d.world.distance_m, 1)} m da câmera`
        : `não projetada: ${REJECT_PT[d.rejected ?? ''] ?? d.rejected ?? '—'}`))))
      : h('p', { class: 'muted small' }, 'Nenhuma detecção acima do limiar neste quadro.'));
  }

  function renderInfo() {
    const s = sources.find(x => x.id === current);
    const hd = frame?.header;
    const cal = hd?.calibration ?? s?.calibration;
    const age = frame ? (performance.now() - frame.at) / 1000 : null;
    info.replaceChildren(
      row('Fonte', s ? `${KIND_PT[s.kind] ?? s.kind}${s.url ? ` · ${s.url}` : ''}${s.path ? ` · ${s.path}` : ''}` : current ?? '—'),
      row('Estado', s ? `${s.enabled ? s.status : 'desativada'}${s.last_error ? ` (${s.last_error})` : ''}` : '—'),
      row('Calibração', cal ? `${cal.valid ? 'válida' : 'inválida'}${cal.version ? ` · versão ${cal.version}` : ''}${cal.reason ? ` · ${cal.reason}` : ''}` : 'sem registro'),
      row('Modelo', hd ? `${hd.model_name} · ${hd.model} · ${hd.device} · limiar ${num(hd.confidence_threshold, 2)}` : '—'),
      row('Quadro', hd ? `#${hd.frame_id} · ${hd.width}×${hd.height} · relógio ${hd.clock === 'sim' ? 'de simulação' : 'real'} t=${num(hd.stamp, 2)} s${age !== null && age > 2.5 ? ` · ATRASADO ${num(age, 1)} s` : ''}` : '—'),
      row('Desempenho', s ? `${num(s.processing.fps, 1)} FPS · latência p50 ${num(s.processing.latency_ms_p50, 0)} ms / p95 ${num(s.processing.latency_ms_p95, 0)} ms · inferência p50 ${num(s.processing.inference_ms_p50, 0)} ms` : '—'),
      row('Cobertura', hd ? `${hd.coverage_zones} zonas monitoradas visíveis` : '—'),
      row('Rejeições (quadro)', hd && Object.keys(hd.rejected).length ? Object.entries(hd.rejected).map(([k, v]) => `${REJECT_PT[k] ?? k}: ${v}`).join(', ') : 'nenhuma'),
      h('p', { class: 'muted small' }, 'Posições são estimativas pela calibração da câmera (com incerteza), nunca a verdade da simulação. Linha tracejada: detecção sem posição no piso.'));
  }
  const row = (k: string, v: string) => h('div', { class: 'kv' }, h('span', {}, k), h('b', {}, v));

  boxes.onchange = conf.onchange = () => draw();
  void loadSources();
  const poll = setInterval(() => void loadSources(), 3000);
  return () => { clearInterval(poll); clearTimeout(retry); socket?.close(); socket = null; frame?.bitmap.close(); };
}
