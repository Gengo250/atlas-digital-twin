// Operational history from the operational database: events, missions (with status history, route revisions
// and replanning stage timings), occupancy transitions, camera observations, restrictions, trajectories.
// Filters, pagination and CSV/JSON export (the export link carries the session cookie; the server checks it).
import { API, get, query } from '../api';
import type { Context } from '../main';
import { SOURCE_PT, chip, download, duration, field, h, isoFromLocal, localInput, modal, num, pager, table, toast, when, type Column } from '../ui';

type Row = Record<string, unknown>;
interface Tab { id: string; label: string; path: string; paged: boolean; filters: [string, string][]; columns: Column<Row>[]; detail?: (r: Row) => void }

const s = (v: unknown) => (v === null || v === undefined || v === '' ? '—' : String(v));
const n = (v: unknown, d = 1) => (typeof v === 'number' ? num(v, d) : '—');

export function mountHistory(root: HTMLElement, _ctx: Context) {
  const now = new Date();
  const from = h('input', { type: 'datetime-local', value: localInput(new Date(now.getTime() - 24 * 3600 * 1000)) });
  const to = h('input', { type: 'datetime-local', value: '' });
  const extra: Record<string, HTMLInputElement> = {};
  const filterBox = h('div', { class: 'filters' });
  const body = h('div', {});
  const tabsBar = h('div', { class: 'subtabs', role: 'tablist' });
  let tab: Tab;
  let offset = 0;
  const limit = 100;

  const TABS: Tab[] = [
    { id: 'events', label: 'Eventos', path: '/api/v1/history/events', paged: true, filters: [['type', 'Tipo'], ['entity_id', 'Entidade'], ['source', 'Fonte'], ['correlation_id', 'Correlação']],
      columns: [{ key: 'observed_at', label: 'Observado', render: r => when(r.observed_at as string) }, { key: 'event_type', label: 'Tipo' },
        { key: 'entity_id', label: 'Entidade', render: r => s(r.entity_id) }, { key: 'source', label: 'Fonte' },
        { key: 'sim_time', label: 't sim (s)', class: 'num', render: r => n(r.sim_time) }, { key: 'confidence', label: 'Conf.', class: 'num', render: r => n(r.confidence, 2) },
        { key: 'payload', label: 'Dados', render: r => h('code', { class: 'small' }, JSON.stringify(r.payload ?? {}).slice(0, 120)) }],
      detail: r => modal(`Evento ${s(r.event_type)}`, h('pre', { class: 'json' }, JSON.stringify(r, null, 1))) },
    { id: 'missions', label: 'Missões', path: '/api/v1/history/missions', paged: true, filters: [['robot_id', 'Robô'], ['status', 'Estado'], ['scenario_run_id', 'Execução de cenário']],
      columns: [{ key: 'created_at', label: 'Criada', render: r => when(r.created_at as string) }, { key: 'robot_id', label: 'Robô' }, { key: 'destination', label: 'Destino' },
        { key: 'status', label: 'Estado', render: r => [chip(r.status as string), r.interrupted ? h('span', { class: 'muted small' }, ' (interrompida)') : null] },
        { key: 'duration_s', label: 'Duração', render: r => duration(r.duration_s as number) }, { key: 'travelled_m', label: 'Distância (m)', class: 'num', render: r => n(r.travelled_m) },
        { key: 'waiting_s', label: 'Espera', render: r => duration(r.waiting_s as number) }, { key: 'replans', label: 'Replan.', class: 'num' },
        { key: 'energy_wh', label: 'Energia (Wh)', class: 'num', render: r => n(r.energy_wh, 2) }],
      detail: r => void missionDetail(String(r.id)) },
    { id: 'occupancy', label: 'Ocupação', path: '/api/v1/history/occupancy', paged: false, filters: [['zone_id', 'Zona'], ['state', 'Estado']],
      columns: [{ key: 'at', label: 'Quando', render: r => when(r.at as string) }, { key: 'zone_id', label: 'Zona' },
        { key: 'previous_state', label: 'De', render: r => chip(r.previous_state as string) }, { key: 'state', label: 'Para', render: r => chip(r.state as string) },
        { key: 'reason', label: 'Motivo', render: r => s(r.reason) }, { key: 'sources', label: 'Fontes', render: r => s((r.sources as string[] | null)?.join(', ')) },
        { key: 'confidence', label: 'Conf.', class: 'num', render: r => n(r.confidence, 2) }] },
    { id: 'observations', label: 'Observações', path: '/api/v1/history/observations', paged: false, filters: [['source_id', 'Fonte'], ['class_name', 'Classe']],
      columns: [{ key: 'at', label: 'Quando', render: r => when(r.at as string) }, { key: 'source_id', label: 'Fonte' }, { key: 'class_name', label: 'Classe' },
        { key: 'confidence', label: 'Conf.', class: 'num', render: r => n(r.confidence, 2) },
        { key: 'x', label: 'Posição estimada (m)', render: r => `(${n(r.x, 2)}, ${n(r.y, 2)}) ± ${n(r.sigma_m, 2)}` },
        { key: 'track_id', label: 'Trilha', render: r => s(r.track_id) }, { key: 'model_version', label: 'Modelo', render: r => s(r.model_version) },
        { key: 'calibration_version', label: 'Calibração', render: r => s(r.calibration_version) }] },
    { id: 'restrictions', label: 'Restrições', path: '/api/v1/history/restrictions', paged: false, filters: [['source', 'Fonte'], ['connection', 'Conexão']],
      columns: [{ key: 'created_at', label: 'Criada', render: r => when(r.created_at as string) }, { key: 'connection', label: 'Conexão' },
        { key: 'source', label: 'Fonte', render: r => SOURCE_PT[r.source as string] ?? s(r.source) }, { key: 'reason', label: 'Motivo' },
        { key: 'status', label: 'Estado', render: r => chip(r.status as string) }, { key: 'ended_at', label: 'Encerrada', render: r => when(r.ended_at as string) },
        { key: 'blocking', label: 'Causas', render: r => s((r.blocking as string[] | null)?.join(', ')) }] },
    { id: 'trajectories', label: 'Trajetórias', path: '/api/v1/history/trajectories', paged: false, filters: [['entity_id', 'Entidade (obrigatório)'], ['session_id', 'Sessão']],
      columns: [{ key: 'at', label: 'Quando', render: r => when(r.at as string) }, { key: 'sim_time', label: 't sim (s)', class: 'num', render: r => n(r.sim_time) },
        { key: 'x', label: 'x (m)', class: 'num', render: r => n(r.x, 2) }, { key: 'y', label: 'y (m)', class: 'num', render: r => n(r.y, 2) },
        { key: 'state', label: 'Estado' }, { key: 'speed', label: 'Vel. (m/s)', class: 'num', render: r => n(r.speed, 2) },
        { key: 'battery', label: 'Bateria (%)', class: 'num', render: r => n(r.battery, 1) }] },
  ];

  function params(format?: string): Record<string, string | number> {
    const p: Record<string, string | number> = { from: isoFromLocal(from.value), to: isoFromLocal(to.value) };
    for (const [k, input] of Object.entries(extra)) if (input.value.trim()) p[k] = input.value.trim();
    if (tab.id !== 'trajectories') {
      if (format === 'csv') p.limit = 100000;          // the export is the whole filtered window (server cap: 100 000 rows)
      else { p.limit = limit; p.offset = offset; }
    }
    if (format) p.format = format;
    return p;
  }

  function selectTab(t: Tab) {
    tab = t; offset = 0;
    tabsBar.querySelectorAll('button').forEach(b => b.classList.toggle('active', b.dataset.tab === t.id));
    for (const k of Object.keys(extra)) delete extra[k];
    filterBox.replaceChildren(field('De', from), field('Até', to), ...t.filters.map(([k, label]) => { const i = h('input', { maxlength: 96 }); extra[k] = i; i.onchange = () => { offset = 0; void load(); }; return field(label, i); }),
      h('button', { onclick: () => { offset = 0; void load(); } }, 'Filtrar'),
      h('button', { class: 'ghost', onclick: () => download(`${t.path}${query(params('csv'))}`, API) }, 'CSV'),
      h('button', { class: 'ghost', onclick: () => void exportJson() }, 'JSON'));
    void load();
  }

  async function exportJson() {
    try {
      const data = await get(`${tab.path}${query(params())}`);
      const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 1)], { type: 'application/json' }));
      const a = h('a', { href: url, download: `${tab.id}.json` }); document.body.appendChild(a); a.click(); a.remove(); URL.revokeObjectURL(url);
    } catch (e) { toast((e as Error).message, 'error'); }
  }

  async function load() {
    if (tab.id === 'trajectories' && !extra.entity_id?.value.trim()) { body.replaceChildren(h('p', { class: 'muted' }, 'Informe a entidade (ex.: amr_01).')); return; }
    body.replaceChildren(h('p', { class: 'muted' }, 'Carregando…'));
    try {
      const data = await get<Row[] | { total: number | null; items: Row[] } | { points: Row[]; stride: number }>(`${tab.path}${query(params())}`);
      if (Array.isArray(data)) body.replaceChildren(table(tab.columns, data, tab.detail), pager(null, offset, limit, o => { offset = o; void load(); }));
      else if ('points' in data) body.replaceChildren(h('p', { class: 'muted small' }, `${data.points.length} pontos (1 a cada ${data.stride} registros do replay).`), table(tab.columns, data.points));
      else body.replaceChildren(table(tab.columns, data.items, tab.detail), pager(data.total, offset, limit, o => { offset = o; void load(); }));
    } catch (e) { body.replaceChildren(h('p', { class: 'error' }, (e as Error).message)); }
  }

  async function missionDetail(id: string) {
    let m: Row & { status_history: Row[]; route_revisions: Row[]; replan_timing: Row[] };
    try { m = await get(`/api/v1/history/missions/${encodeURIComponent(id)}`); } catch (e) { toast((e as Error).message, 'error'); return; }
    const STAGE_PT: Record<string, string> = {
      observation_to_confirmation_s: 'observação → confirmação', restriction_to_decision_s: 'restrição → decisão', planning_s: 'planejamento no grafo',
      decision_to_goal_s: 'decisão → meta aceita pelo Nav2', restriction_to_goal_s: 'restrição → nova rota em execução',
    };
    modal(`Missão ${id}`, h('div', { class: 'detail' },
      h('p', {}, chip(m.status as string), ` ${s(m.robot_id)} → ${s(m.destination)} · ${s(m.detail)}`),
      h('div', { class: 'kv' }, h('span', {}, 'Duração'), h('b', {}, duration(m.duration_s as number))),
      h('div', { class: 'kv' }, h('span', {}, 'Distância planejada / percorrida'), h('b', {}, `${n(m.planned_distance_m)} m / ${n(m.travelled_m)} m`)),
      h('div', { class: 'kv' }, h('span', {}, 'Espera por motivo'), h('b', {}, Object.entries((m.waiting_by_reason as Record<string, number>) ?? {}).map(([k, v]) => `${k}: ${duration(v)}`).join(', ') || '—')),
      h('div', { class: 'kv' }, h('span', {}, 'Energia (bateria simulada)'), h('b', {}, `${n(m.energy_wh, 2)} Wh`)),
      h('h3', {}, 'Estados'), table([{ key: 'at', label: 'Quando', render: r => when(r.at as string) }, { key: 'status', label: 'Estado', render: r => chip(r.status as string) },
        { key: 'detail', label: 'Detalhe', render: r => s(r.detail) }, { key: 'waiting_for', label: 'Aguardando', render: r => s(r.waiting_for) }], m.status_history),
      h('h3', {}, 'Revisões de rota'), table([{ key: 'revision', label: 'Rev.' }, { key: 'reason', label: 'Motivo' }, { key: 'distance_m', label: 'Distância (m)', render: r => n(r.distance_m) },
        { key: 'planning_ms', label: 'Planej. (ms)', render: r => n(r.planning_ms, 1) }, { key: 'closed_connections', label: 'Conexões fechadas', render: r => s((r.closed_connections as string[] | null)?.join(', ')) },
        { key: 'restriction_sources', label: 'Fontes', render: r => s((r.restriction_sources as string[] | null)?.map(x => SOURCE_PT[x] ?? x).join(', ')) }], m.route_revisions),
      m.replan_timing.length ? h('div', {}, h('h3', {}, 'Tempo de replanejamento por etapa'), ...m.replan_timing.map(t => h('div', { class: 'timing' },
        h('b', {}, `motivo: ${s(t.reason)}`),
        ...Object.entries((t.stages as Record<string, number>) ?? {}).map(([k, v]) => h('div', { class: 'kv' }, h('span', {}, STAGE_PT[k] ?? k), h('b', {}, `${num(v, 3)} s`)))))) : null));
  }

  for (const t of TABS) tabsBar.append(h('button', { 'data-tab': t.id, role: 'tab', onclick: () => selectTab(t) }, t.label));
  root.append(h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Histórico operacional'),
    h('span', { class: 'muted small' }, 'Fonte: banco operacional (PostgreSQL). Horários locais; filtros enviados em UTC.')), tabsBar, filterBox, body));
  selectTab(TABS[0]!);
}

