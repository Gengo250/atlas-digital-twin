// Camera monitoring console (Phase 15): every registered camera (8 fixed industrial, the onboard camera of each
// AMR, configured external sources), grouped, each with its connection, video and inference state; one camera or
// a grid (2, 2 × 2, 3 × 3, free selection) of independent streams; persistent per-camera settings (ADMIN:
// inference on/off, rates, preview quality, inference size, threshold, operational monitoring) stored by the
// Gateway; on-demand detection for any viewer (no configuration change); calibration and coverage details.
// Connection and inference are separate states: a camera can show raw video with inference off.
import { API, PERCEPTION, get, put } from '../api';
import type { Context } from '../main';
import { LABEL_PT, h, num, toast } from '../ui';
import {
  CHIP, CONNECTION_PT, GROUPS, INFERENCE_PT, LAYOUTS, currentFps, freshness, gridColumns, inferenceButton, settled, tileStream,
  type CameraSource, type Layout, type SourceSettings,
} from '../cameraState';
import { COLOURS, CameraTile } from './cameraTile';

interface ConfigRow { id: string; version: number; settings: Partial<SourceSettings>; active: boolean; label: string }
interface CoverageCamera { id: string; source_id: string; floor_effective_cells: number; floor_geometric_cells: number; effective_range_m: number;
  range_m: number; monitoring: boolean; zones?: Record<string, number> }
interface Coverage { cameras: CoverageCamera[]; params: Record<string, unknown>; note: string }

const REJECT_PT: Record<string, string> = {
  calibration_invalid: 'sem calibração válida', truncated: 'cortado na borda', occluded: 'ocluído', no_ground: 'sem contato com o piso',
  out_of_range: 'fora do alcance', uncertain: 'incerteza alta', outside_area: 'fora da área monitorada',
};
const KIND_PT: Record<string, string> = { sim_fixed: 'Câmera fixa (simulada)', sim_onboard: 'Câmera embarcada (simulada)', file: 'Vídeo gravado', usb: 'Câmera USB', rtsp: 'Stream RTSP', http: 'Stream HTTP' };
const ORIGIN_PT: Record<string, string> = { profile: 'padrão do perfil', gateway: 'configuração salva', runtime: 'ajuste temporário (não salvo)', cli: 'fixado na linha de comando' };
const QUALITY_PT: Record<string, string> = { auto: 'Automática', low: 'Baixa (640 px)', medium: 'Média (960 px)', high: 'Alta (resolução da câmera)' };
const STORE = 'atlas.cameras.layout.v1';

export function mountCameras(root: HTMLElement, ctx: Context) {
  const admin = ctx.can('perception.config');
  let sources: CameraSource[] = [];
  let config = new Map<string, ConfigRow>();
  let coverage: Coverage | null = null;
  let serviceError = '';
  const saved = (() => { try { return JSON.parse(localStorage.getItem(STORE) ?? '{}') as { layout?: Layout; tiles?: string[] }; } catch { return {}; } })();
  let layout: Layout = saved.layout ?? '1';
  let tileIds: string[] = saved.tiles ?? [];
  let selected: string | null = tileIds[0] ?? null;
  const demand = new Set<string>();                 // on-demand detection requested by this viewer
  const pending = new Map<string, { wanted: boolean; since: number }>();
  const tiles = new Map<string, CameraTile>();
  let showBoxes = true, showDetails = true;

  const list = h('div', { class: 'source-groups', id: 'camera-catalogue' });
  const summary = h('div', { class: 'muted small', id: 'camera-summary' });
  const grid = h('div', { class: 'tile-grid', id: 'camera-grid' });
  const banner = h('div', { class: 'camera-banner', hidden: true });
  const details = h('div', { class: 'camera-details', id: 'camera-details' });
  const dets = h('div', { class: 'det-list' });
  const layoutSel = h('div', { class: 'layout-switch', role: 'group', 'aria-label': 'Modo de exibição' },
    ...LAYOUTS.map(l => h('button', { class: 'small ghost', 'data-layout': l.id, onclick: () => setLayout(l.id) }, l.label)));
  const boxes = h('input', { type: 'checkbox', checked: true, id: 'cam-boxes' });
  const conf = h('input', { type: 'checkbox', checked: true, id: 'cam-conf' });
  boxes.onchange = () => { showBoxes = boxes.checked; for (const t of tiles.values()) { t.showBoxes = showBoxes; t.draw(); } };
  conf.onchange = () => { showDetails = conf.checked; for (const t of tiles.values()) { t.showDetails = showDetails; t.draw(); } };

  root.append(h('div', { class: 'cameras v2' },
    h('aside', { class: 'panel catalogue' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Câmeras registradas')), summary, list,
      h('p', { class: 'muted small' }, 'Câmeras simuladas são renderizadas pelo gêmeo a partir do estado do motor; não são imagens reais. Clique para abrir; “+” adiciona à grade.')),
    h('section', { class: 'panel camera-main' },
      h('div', { class: 'panel-head' }, h('h2', { id: 'cam-title' }, 'Monitoramento'), layoutSel,
        h('label', { class: 'inline' }, boxes, ' caixas'), h('label', { class: 'inline' }, conf, ' confiança e trilha')),
      banner, grid),
    h('aside', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Câmera selecionada')), details, h('h3', {}, 'Detecções do quadro'), dets)));

  const label = (id: string) => sources.find(s => s.id === id)?.label ?? id;
  const inferenceNow = (id: string) => sources.find(s => s.id === id)?.inference.state ?? null;
  const persist = () => localStorage.setItem(STORE, JSON.stringify({ layout, tiles: tileIds }));

  // ------------------------------------------------------------------ data
  async function loadSources() {
    try {
      sources = await get<CameraSource[]>('/api/v1/perception/sources', PERCEPTION);
      serviceError = '';
    } catch (e) { serviceError = `Serviço de percepção indisponível: ${(e as Error).message}`; }
    for (const [id, p] of pending) {
      const s = sources.find(x => x.id === id);
      if (s && settled(s, p.wanted)) pending.delete(id);
      else if (performance.now() - p.since > 12000) { pending.delete(id); toast(`${label(id)}: o serviço de percepção não confirmou a mudança.`, 'error'); }
    }
    if (!tileIds.length && sources.length) {
      const first = sources.find(s => s.id === 'fixed:cam_06') ?? sources[0]!;
      tileIds = [first.id]; selected = first.id;
    }
    tileIds = tileIds.filter(id => !sources.length || sources.some(s => s.id === id));
    renderCatalogue(); syncTiles(); renderDetails();
  }
  async function loadConfig() {
    try { config = new Map((await get<ConfigRow[]>('/api/v1/config/sources', API)).map(r => [r.id, r])); }
    catch { /* the catalogue still works; saving needs the Gateway */ }
  }
  async function loadCoverage() {
    if (coverage) return;
    try { coverage = await get<Coverage>('/api/v1/perception/coverage', PERCEPTION); renderDetails(); } catch { /* optional */ }
  }

  // ------------------------------------------------------------------ catalogue
  function renderCatalogue() {
    banner.hidden = !serviceError; banner.textContent = serviceError;
    const count = (g: string) => sources.filter(s => s.group === g).length;
    const sim = sources.filter(s => s.group !== 'external').length;
    summary.textContent = sources.length
      ? `${sim} câmeras simuladas registradas (${count('fixed')} fixas, ${count('onboard')} embarcadas)${count('external') ? ` · ${count('external')} fontes externas` : ''} · ${sources.filter(s => s.inference_running).length} com inferência em execução`
      : serviceError ? '' : 'Carregando catálogo…';
    summary.dataset.registered = String(sim); summary.dataset.fixed = String(count('fixed')); summary.dataset.onboard = String(count('onboard'));
    const now = Date.now() / 1000;
    list.replaceChildren(...GROUPS.filter(g => sources.some(s => s.group === g.id)).map(g => h('section', { class: 'source-group', 'data-group': g.id },
      h('h3', {}, g.title),
      ...sources.filter(s => s.group === g.id).map(s => {
        const fps = currentFps(s);
        const card = h('div', { class: `source-card ${s.id === selected ? 'active' : ''} ${tileIds.includes(s.id) ? 'shown' : ''}`, 'data-source': s.id },
          h('button', { class: 'source-pick', onclick: () => openSingle(s.id), title: `Abrir ${s.label}` },
            s.thumbnail_at ? h('img', { class: 'thumb', alt: '', loading: 'lazy', src: `${PERCEPTION}/api/v1/perception/sources/${encodeURIComponent(s.id)}/thumbnail.jpg?t=${Math.round(s.thumbnail_at)}` })
              : h('span', { class: 'thumb empty' }, '—'),
            h('span', { class: 'source-text' },
              h('b', {}, s.label),
              h('small', {}, s.location ?? (s.robot_id ? `a bordo do ${s.robot_id.toUpperCase()}` : KIND_PT[s.kind] ?? s.kind)),
              h('span', { class: 'source-meta' },
                h('span', { class: `chip ${CHIP[s.connection_status] ?? ''}`, 'data-role': 'connection' }, CONNECTION_PT[s.connection_status] ?? s.connection_status),
                h('span', { class: `chip ${CHIP[s.inference.state] ?? ''}`, 'data-role': 'inference' }, INFERENCE_PT[s.inference.state] ?? s.inference.state)),
              h('span', { class: 'muted small' },
                `${s.stream.streaming ? 'vídeo ao vivo' : 'vídeo sob demanda'} · ${fps !== null ? `${num(fps, 1)} FPS` : '— FPS'} · calibração ${s.calibration_status === 'valid' ? 'válida' : s.calibration_status === 'invalid' ? 'inválida' : '—'} · ${freshness(s.last_frame_at, now)}`))),
          h('button', { class: 'small ghost add', title: tileIds.includes(s.id) ? 'Já na grade' : 'Adicionar à grade', disabled: tileIds.includes(s.id),
            onclick: () => addToGrid(s.id) }, '+'));
        return card;
      }))));
    for (const b of layoutSel.querySelectorAll<HTMLButtonElement>('button')) b.classList.toggle('on', b.dataset.layout === layout);
  }

  // ------------------------------------------------------------------ grid
  function setLayout(l: Layout) {
    layout = l;
    const slots = LAYOUTS.find(x => x.id === l)!.slots;
    if (tileIds.length > slots) tileIds = tileIds.slice(0, slots);
    if (l !== 'custom' && l !== '1' && tileIds.length < slots) {
      // Fill free slots with cameras not shown yet (fixed and onboard mixed, in catalogue order).
      for (const s of sources) { if (tileIds.length >= slots) break; if (!tileIds.includes(s.id) && s.active) tileIds.push(s.id); }
    }
    persist(); renderCatalogue(); syncTiles(); renderDetails();
  }
  function openSingle(id: string) {
    selected = id;
    if (layout === '1') tileIds = [id];
    else if (!tileIds.includes(id)) {
      const slots = LAYOUTS.find(x => x.id === layout)!.slots;
      if (tileIds.length < slots) tileIds.push(id);
      else tileIds[Math.max(0, tileIds.indexOf(selected ?? '') >= 0 ? tileIds.indexOf(selected!) : tileIds.length - 1)] = id;
    }
    persist(); renderCatalogue(); syncTiles(); renderDetails();
  }
  function addToGrid(id: string) {
    if (tileIds.includes(id)) return;
    if (layout === '1') layout = tileIds.length ? '2' : '1';
    const slots = LAYOUTS.find(x => x.id === layout)!.slots;
    if (tileIds.length >= slots) layout = slots < 4 ? '4' : slots < 9 ? '9' : 'custom';
    tileIds.push(id); selected = id;
    persist(); renderCatalogue(); syncTiles(); renderDetails();
  }
  function removeTile(id: string) {
    tileIds = tileIds.filter(x => x !== id);
    if (selected === id) selected = tileIds[0] ?? null;
    if (layout !== 'custom' && tileIds.length <= 1) layout = '1';
    persist(); renderCatalogue(); syncTiles(); renderDetails();
  }
  function syncTiles() {
    const stream = tileStream(layout, tileIds.length);
    for (const [id, t] of tiles) if (!tileIds.includes(id)) { t.dispose(); tiles.delete(id); }
    for (const id of tileIds) {
      const options = { ...stream, inference: demand.has(id) };
      let t = tiles.get(id);
      if (!t) {
        t = new CameraTile(id, options, {
          label, inferenceNow,
          onSelect: tile => { selected = tile.sourceId; renderCatalogue(); renderDetails(); for (const x of tiles.values()) x.setSelected(x === tile); },
          onExpand: tile => { layout = '1'; tileIds = [tile.sourceId]; selected = tile.sourceId; persist(); renderCatalogue(); syncTiles(); renderDetails(); },
          onRemove: tileIds.length > 1 || layout !== '1' ? tile => removeTile(tile.sourceId) : undefined,
          onFrame: tile => { if (tile.sourceId === selected) renderDetections(); },
        });
        t.showBoxes = showBoxes; t.showDetails = showDetails;
        tiles.set(id, t);
      } else t.setOptions(options);
      t.setSelected(id === selected);
    }
    grid.replaceChildren(...tileIds.map(id => tiles.get(id)!.el));
    grid.style.gridTemplateColumns = `repeat(${gridColumns(layout, tileIds.length)}, minmax(0, 1fr))`;
    grid.dataset.layout = layout; grid.dataset.tiles = String(tileIds.length);
    document.getElementById('cam-title')!.textContent = tileIds.length === 1 ? label(tileIds[0]!) : `Monitoramento · ${tileIds.length} câmeras`;
    if (!tileIds.length) grid.replaceChildren(h('div', { class: 'empty' }, 'Selecione uma câmera no catálogo.'));
  }

  // ------------------------------------------------------------------ details and controls
  async function saveSettings(id: string, changes: Partial<SourceSettings>, inferenceChange: boolean | null = null) {
    await loadConfig();
    const row = config.get(id);
    if (!row) { toast(`${label(id)} não está no catálogo do Gateway: configuração não pode ser salva.`, 'error'); return; }
    if (inferenceChange !== null) pending.set(id, { wanted: inferenceChange, since: performance.now() });
    renderDetails();
    try {
      const out = await put<ConfigRow & { perception: { applied: boolean; error: string | null } }>(`/api/v1/config/sources/${encodeURIComponent(id)}/settings`, { version: row.version, settings: changes });
      config.set(id, out);
      toast(out.perception.applied ? `${label(id)}: configuração salva e aplicada.` : `${label(id)}: configuração salva; será aplicada quando o serviço de percepção sincronizar (${out.perception.error ?? 'sem resposta'}).`, out.perception.applied ? 'ok' : 'info');
    } catch (e) {
      pending.delete(id);
      toast(`${label(id)}: ${(e as Error).message}`, 'error');
    }
    await loadSources();
  }

  function renderDetails() {
    const s = sources.find(x => x.id === selected);
    if (!s) { details.replaceChildren(h('p', { class: 'muted small' }, serviceError || 'Selecione uma câmera.')); dets.replaceChildren(); return; }
    const tile = tiles.get(s.id);
    const hd = tile?.header ?? null;
    const p = pending.get(s.id) ?? null;
    const btn = inferenceButton(s, p ? p.wanted : null);
    const now = Date.now() / 1000;
    const cal = hd?.calibration ?? s.calibration;
    const cov = coverage?.cameras.find(c => c.source_id === s.id);
    const row = (k: string, v: string | Node, role = '') => h('div', { class: 'kv', 'data-role': role || null }, h('span', {}, k), typeof v === 'string' ? h('b', {}, v) : v);
    const settings = s.settings;
    const controls: Node[] = [];
    if (admin) {
      const fps = h('input', { type: 'number', min: .2, max: 15, step: .5, value: String(settings.inference_fps), 'aria-label': 'FPS de inferência' });
      const occ = h('input', { type: 'checkbox', checked: settings.occupancy, 'aria-label': 'Monitoramento operacional' });
      const quality = h('select', { 'aria-label': 'Qualidade da prévia' }, ...Object.entries(QUALITY_PT).map(([k, v]) => h('option', { value: k }, v)));
      quality.value = settings.preview_quality;
      const pfps = h('input', { type: 'number', min: .5, max: 15, step: .5, value: String(settings.preview_fps), 'aria-label': 'FPS da prévia' });
      const size = h('select', { 'aria-label': 'Resolução de inferência' }, h('option', { value: '' }, 'padrão da fonte'), ...[480, 640, 800, 960, 1280].map(v => h('option', { value: String(v) }, `${v} px`)));
      size.value = settings.image_size ? String(settings.image_size) : '';
      const thr = h('input', { type: 'number', min: .05, max: .95, step: .05, value: settings.confidence_threshold ?? '', placeholder: 'global', 'aria-label': 'Limiar de confiança' });
      controls.push(
        h('div', { class: 'cam-actions' },
          h('button', { class: btn.enable ? '' : 'warn', id: 'inference-toggle', disabled: btn.busy, onclick: () => void saveSettings(s.id, { inference_enabled: btn.enable }, btn.enable) }, btn.label)),
        h('details', { class: 'cam-settings' }, h('summary', {}, 'Configuração da câmera'),
          h('div', { class: 'settings-grid' },
            h('label', {}, 'FPS de inferência', fps), h('label', {}, 'Resolução de inferência', size),
            h('label', {}, 'Limiar de confiança', thr), h('label', {}, 'Qualidade da prévia', quality), h('label', {}, 'FPS da prévia', pfps),
            h('label', { class: 'inline' }, occ, ' Contribui para a ocupação operacional')),
          h('button', { class: 'small', onclick: () => void saveSettings(s.id, {
            inference_fps: Number(fps.value), occupancy: occ.checked, preview_quality: quality.value as SourceSettings['preview_quality'],
            preview_fps: Number(pfps.value), image_size: size.value ? Number(size.value) : null,
            confidence_threshold: thr.value === '' ? null : Number(thr.value) }) }, 'Salvar configuração'),
          h('p', { class: 'muted small' }, `Origem atual: ${ORIGIN_PT[s.settings_origin] ?? s.settings_origin}${s.settings_version ? ` (versão ${s.settings_version})` : ''}. As mudanças são salvas no banco operacional e sobrevivem a reinícios.`)));
    }
    const onDemand = h('input', { type: 'checkbox', checked: demand.has(s.id), id: 'demand-toggle' });
    onDemand.onchange = () => { if (onDemand.checked) demand.add(s.id); else demand.delete(s.id); syncTiles(); renderDetails(); };
    details.replaceChildren(
      h('div', { class: 'detail-title' }, h('b', {}, s.label), h('small', { class: 'muted' }, `${KIND_PT[s.kind] ?? s.kind} · ${s.id}${s.location ? ` · ${s.location}` : ''}`)),
      row('Conexão', h('span', {}, h('span', { class: `chip ${CHIP[s.connection_status] ?? ''}` }, CONNECTION_PT[s.connection_status] ?? s.connection_status),
        s.last_error ? h('small', { class: 'muted' }, ` ${s.last_error}`) : null), 'connection'),
      row('Vídeo', `${s.stream.streaming ? `ao vivo · ${s.stream.viewers} ${s.stream.viewers === 1 ? 'espectador' : 'espectadores'}` : 'sob demanda (ninguém assistindo)'} · última imagem ${freshness(s.last_frame_at, now)}`, 'video'),
      row('Inferência', h('span', {}, h('span', { class: `chip ${CHIP[s.inference.state] ?? ''}`, id: 'inference-state' }, INFERENCE_PT[s.inference.state] ?? s.inference.state),
        h('small', { class: 'muted' }, ` ${s.inference_enabled ? 'contínua' : s.inference.demand ? `sob demanda (${s.inference.demand})` : 'desligada'} · alvo ${num(s.inference.target_fps, 1)} FPS · concedido ${num(s.inference.scheduled_fps, 1)} FPS${s.inference.tier ? ` · prioridade ${s.inference.tier === 'operational' ? 'operacional' : s.inference.tier === 'viewed' ? 'visualizada' : 'segundo plano'}` : ''}${s.inference.reason ? ` · ${s.inference.reason}` : ''}`)), 'inference'),
      row('Monitoramento operacional', s.occupancy_active ? 'ativo (observações alimentam a ocupação)' : settings.occupancy ? 'configurado, inativo sem inferência em execução' : 'não contribui', 'occupancy'),
      row('Desempenho', s.inference_running ? `${num(s.processing.fps, 1)} FPS · inferência p50 ${num(s.processing.inference_ms_p50, 0)} ms · ponta a ponta p50 ${num(s.processing.latency_ms_p50, 0)} ms / p95 ${num(s.processing.latency_ms_p95, 0)} ms`
        : currentFps(s) !== null ? `vídeo ${num(currentFps(s), 1)} FPS (sem inferência)` : '—'),
      row('Última detecção', freshness(s.last_detection_at, now)),
      row('Calibração', cal ? `${cal.valid ? 'válida' : 'inválida'}${cal.version ? ` · versão ${cal.version}` : ''}${cal.reason ? ` · ${cal.reason}` : ''}` : s.kind.startsWith('sim_') ? 'simulada: pose exata do renderizador (validada no primeiro quadro processado)' : 'sem registro', 'calibration'),
      row('Cobertura', cov ? `${cov.floor_effective_cells} m² de piso no alcance efetivo (≤ ${num(cov.effective_range_m, 0)} m) · ${cov.floor_geometric_cells} m² visíveis geometricamente${cov.zones ? ` · zonas: ${Object.entries(cov.zones).sort((a, b) => b[1] - a[1]).slice(0, 6).map(([z, f]) => `${z} ${num(f * 100, 0)}%`).join(', ')}` : ''}`
        : s.kind === 'sim_onboard' ? `alcance efetivo 15 m à frente do robô (móvel)` : coverage ? '—' : 'carregando…', 'coverage'),
      s.ros_topics ? row('Tópicos ROS', `${s.ros_topics.image} · ${s.ros_topics.detections}`) : '',
      h('label', { class: 'inline demand' }, onDemand, ' Detecção sob demanda nesta tela (não altera a configuração)'),
      ...controls,
      !admin ? h('p', { class: 'muted small' }, 'Somente administradores alteram a configuração das câmeras.') : '');
    renderDetections();
    void loadCoverage();
  }

  function renderDetections() {
    const tile = selected ? tiles.get(selected) : undefined;
    const f = tile?.header;
    const v = tile?.view();
    if (!f) { dets.replaceChildren(h('p', { class: 'muted small' }, tile ? 'Aguardando quadros.' : 'Câmera fora da grade.')); return; }
    if (f.inference && !f.inference.ran) { dets.replaceChildren(h('p', { class: 'muted small' }, 'Vídeo sem inferência: nenhuma detecção é calculada para este quadro.')); return; }
    const head = h('p', { class: 'muted small' }, `Quadro ${f.frame_id} · ${f.model_name} ${f.model} · limiar ${num(f.confidence_threshold, 2)} · ${f.detections.length} detecções${v?.stale ? ' · QUADRO DESATUALIZADO' : ''}`);
    dets.replaceChildren(head, f.detections.length ? h('ul', { class: 'det-items' }, ...f.detections.map(d => h('li', {},
      h('i', { class: 'dot', style: `background:${COLOURS[d.label] ?? 'var(--text)'}` }),
      h('b', {}, LABEL_PT[d.label] ?? d.label), ` ${num(d.confidence * 100, 0)}%`,
      d.track_id ? h('span', { class: 'muted small' }, ` · trilha ${d.track_id.split(':').pop()} (${d.track_state === 'confirmed' ? 'confirmada' : d.track_state === 'tentative' ? 'provisória' : d.track_state})`) : null,
      h('div', { class: 'muted small' }, d.world ? `posição estimada (${num(d.world.x, 2)}, ${num(d.world.y, 2)}) m ± ${num(d.world.sigma_m, 2)} m · ${num(d.world.distance_m, 1)} m da câmera`
        : `não projetada: ${REJECT_PT[d.rejected ?? ''] ?? d.rejected ?? '—'}`))))
      : h('p', { class: 'muted small' }, 'Nenhuma detecção acima do limiar neste quadro.'));
  }

  void loadConfig();
  void loadSources();
  const poll = setInterval(() => void loadSources(), 2000);
  const cfgPoll = setInterval(() => void loadConfig(), 15000);
  return () => { clearInterval(poll); clearInterval(cfgPoll); for (const t of tiles.values()) t.dispose(); tiles.clear(); };
}


