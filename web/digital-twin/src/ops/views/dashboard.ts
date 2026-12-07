// Operational indicators computed by the Gateway from persisted records (operational database), never from
// the live view: missions, per-robot utilisation, waiting by reason, replanning latency, alerts, blocked
// zones, restrictions by source. Window: last hours, a recorded session or a scenario run.
import { get, query } from '../api';
import type { Context } from '../main';
import { SOURCE_PT, bars, duration, field, h, kpi, num, pct, select, table, toast } from '../ui';
import { ALERT_TYPE_PT } from './alerts';

interface Summary {
  window: Record<string, unknown>;
  missions: { total: number; by_status: Record<string, number>; success_rate: number | null; duration_mean_s: number | null; duration_p95_s: number | null; distance_m: number };
  robots: Record<string, { missions: number; succeeded: number; travelled_m: number; busy_s: number; waiting_s: number; replans: number; energy_wh: number }>;
  waiting_by_reason_s: Record<string, number>;
  replans: { by_reason: Record<string, number>; latency_p50_s: number | null; latency_p95_s: number | null; samples: number };
  alerts: { by_type: Record<string, number>; by_severity: Record<string, number>; by_status: Record<string, number>; ack_p50_s: number | null; resolve_p50_s: number | null };
  zones_blocked_s: Record<string, number>; restrictions: Record<string, { count: number; active_s: number }>; events: Record<string, number>; source: string;
}
const WAIT_PT: Record<string, string> = { station: 'estação ocupada', corridor: 'corredor estreito', robot: 'outro veículo', person: 'pessoa', unspecified: 'não informado' };
const STATUS_PT: Record<string, string> = { succeeded: 'concluídas', failed: 'falharam', blocked: 'bloqueadas', canceled: 'canceladas', rejected: 'recusadas', active: 'em andamento', waiting: 'aguardando', pending: 'pendentes', recovering: 'recuperando' };
const REPLAN_PT: Record<string, string> = { obstacle: 'obstáculo da simulação', visual_occupancy: 'ocupação visual', manual: 'restrição manual', navigation_failed: 'falha do Nav2' };

export function mountDashboard(root: HTMLElement, _ctx: Context) {
  const windowSel = select([['1', 'Última hora'], ['8', 'Últimas 8 h'], ['24', 'Últimas 24 h'], ['168', 'Últimos 7 dias'], ['session', 'Sessão gravada…'], ['run', 'Execução de cenário…']], '24', { 'aria-label': 'Período' });
  const target = select([], '', { 'aria-label': 'Sessão ou execução', hidden: true });
  const body = h('div', {});
  root.append(h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Indicadores operacionais'),
    h('div', { class: 'filters' }, field('Período', windowSel), target, h('button', { class: 'ghost', onclick: () => void load() }, 'Atualizar'))), body));

  async function fillTargets() {
    target.replaceChildren();
    try {
      if (windowSel.value === 'session') for (const s of await get<{ id: string; started_at: string; kind: string }[]>('/api/v1/history/sessions?limit=50'))
        target.append(h('option', { value: s.id }, `${new Date(s.started_at).toLocaleString('pt-BR')} · ${s.kind}`));
      if (windowSel.value === 'run') for (const r of await get<{ id: string; scenario_id: string; variant: string | null; started_at: string }[]>('/api/v1/scenarios/runs?limit=50'))
        target.append(h('option', { value: r.id }, `${r.scenario_id}${r.variant ? `/${r.variant}` : ''} · ${r.started_at ? new Date(r.started_at).toLocaleString('pt-BR') : ''}`));
    } catch (e) { toast((e as Error).message, 'error'); }
  }

  async function load() {
    const w = windowSel.value;
    const p = w === 'session' ? { session_id: target.value } : w === 'run' ? { scenario_run_id: target.value }
      : { from: new Date(Date.now() - Number(w) * 3600 * 1000).toISOString() };
    body.replaceChildren(h('p', { class: 'muted' }, 'Calculando…'));
    let s: Summary;
    try { s = await get<Summary>(`/api/v1/dashboard/summary${query(p)}`); } catch (e) { body.replaceChildren(h('p', { class: 'error' }, (e as Error).message)); return; }
    const robots = Object.entries(s.robots).map(([id, r]) => ({ id, ...r }));
    body.replaceChildren(
      h('div', { class: 'kpis' },
        kpi('Missões', String(s.missions.total), Object.entries(s.missions.by_status).map(([k, v]) => `${v} ${STATUS_PT[k] ?? k}`).join(' · ')),
        kpi('Taxa de sucesso', pct(s.missions.success_rate, 1), 'concluídas / encerradas'),
        kpi('Duração média', duration(s.missions.duration_mean_s), `p95 ${duration(s.missions.duration_p95_s)}`),
        kpi('Distância percorrida', `${num(s.missions.distance_m, 0)} m`, 'medida pela telemetria'),
        kpi('Replanejamento p50 / p95', `${num(s.replans.latency_p50_s, 2)} / ${num(s.replans.latency_p95_s, 2)} s`, `${s.replans.samples} amostras (restrição → nova rota)`),
        kpi('Alertas', String(Object.values(s.alerts.by_type).reduce((a, b) => a + b, 0)), `reconhecimento p50 ${duration(s.alerts.ack_p50_s)}`)),
      h('div', { class: 'grid2' },
        h('div', {}, h('h3', {}, 'Por robô'), table([
          { key: 'id', label: 'Robô' }, { key: 'missions', label: 'Missões', class: 'num' }, { key: 'succeeded', label: 'Concluídas', class: 'num' },
          { key: 'travelled_m', label: 'Distância (m)', class: 'num', render: r => num(r.travelled_m as number, 0) },
          { key: 'busy_s', label: 'Em missão', render: r => duration(r.busy_s as number) }, { key: 'waiting_s', label: 'Esperando', render: r => duration(r.waiting_s as number) },
          { key: 'replans', label: 'Replan.', class: 'num' }, { key: 'energy_wh', label: 'Energia (Wh)', class: 'num', render: r => num(r.energy_wh as number, 1) },
        ], robots as unknown as Record<string, unknown>[])),
        h('div', {}, h('h3', {}, 'Tempo de espera por motivo'), bars(s.waiting_by_reason_s, ' s', WAIT_PT))),
      h('div', { class: 'grid3' },
        h('div', {}, h('h3', {}, 'Replanejamentos por motivo'), bars(s.replans.by_reason, '', REPLAN_PT)),
        h('div', {}, h('h3', {}, 'Alertas por tipo'), bars(s.alerts.by_type, '', ALERT_TYPE_PT)),
        h('div', {}, h('h3', {}, 'Restrições por fonte'), bars(Object.fromEntries(Object.entries(s.restrictions).map(([k, v]) => [k, v.count])), '', SOURCE_PT))),
      h('div', { class: 'grid2' },
        h('div', {}, h('h3', {}, 'Zonas com mais tempo bloqueadas'), bars(s.zones_blocked_s, ' s')),
        h('div', {}, h('h3', {}, 'Eventos registrados'), bars(Object.fromEntries(Object.entries(s.events).sort((a, b) => b[1] - a[1]).slice(0, 12))))),
      h('p', { class: 'muted small' }, `Fonte: ${s.source === 'operational database' ? 'banco operacional (registros persistidos)' : s.source}. Bateria e energia são do modelo simulado.`));
  }

  windowSel.onchange = async () => {
    target.hidden = !['session', 'run'].includes(windowSel.value);
    if (!target.hidden) await fillTargets();
    void load();
  };
  target.onchange = () => void load();
  void load();
}
