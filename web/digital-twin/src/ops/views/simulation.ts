// Isolated scenarios: catalogue (variants, parameters), start a run (its own ROS domain and Gateway port: the
// live operation is never touched), runs with their checks and measured results, cancel.
import { get, post } from '../api';
import type { Context } from '../main';
import { chip, field, h, modal, num, select, table, toast, when } from '../ui';

interface Scenario { id: string; name: string; description: string; variants: Record<string, string>; parameters: Record<string, unknown>; duration_s: number; robots: string[] | string; perception: unknown }
interface Check { passed: boolean; detail?: string; value?: unknown; [k: string]: unknown }
const checksOf = (r: Run) => Object.entries(r.results?.checks ?? {}).map(([name, c]) => ({ ...c, name }));
interface Run {
  id: string; scenario_id: string; variant: string | null; status: string; seed: number; started_at: string | null; ended_at: string | null;
  metrics: Record<string, unknown> | null; results: { checks?: Record<string, Check>; passed?: boolean; [k: string]: unknown } | null;
  error: string | null; requested_by: string | null; isolation: Record<string, unknown> | null; config_sha256: string | null; [k: string]: unknown;
}

export function mountSimulation(root: HTMLElement, ctx: Context) {
  const catalogue = h('div', { class: 'scenario-grid' });
  const runsBox = h('div', {});
  root.append(h('div', { class: 'stack' },
    h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Cenários de simulação'),
      h('span', { class: 'muted small' }, 'Cada execução roda isolada (domínio ROS e porta próprios); a operação ao vivo não é afetada.')), catalogue),
    h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Execuções')), runsBox)));

  async function load() {
    try {
      const defs = await get<Scenario[]>('/api/v1/scenarios');
      catalogue.replaceChildren(...defs.map(card));
    } catch (e) { catalogue.replaceChildren(h('p', { class: 'error' }, (e as Error).message)); }
    await loadRuns();
  }

  function card(d: Scenario) {
    const variants = Object.entries(d.variants);
    const variant = variants.length ? select(variants as [string, string][], variants[0]![0], { 'aria-label': 'Variante' }) : null;
    const seed = h('input', { type: 'number', value: 7, min: 0, max: 2 ** 31 - 1, 'aria-label': 'Semente' });
    const params = h('textarea', { rows: 3, 'aria-label': 'Parâmetros (JSON)' }, JSON.stringify(d.parameters ?? {}, null, 1));
    return h('div', { class: 'scenario' },
      h('h3', {}, d.name), h('p', { class: 'muted small' }, d.description),
      h('div', { class: 'muted small' }, `Duração máx. ${Math.round(d.duration_s / 60)} min · robôs: ${Array.isArray(d.robots) ? d.robots.join(', ') : d.robots}`),
      ctx.can('scenario.run') ? h('div', { class: 'form' }, variant ? field('Variante', variant) : null, field('Semente', seed), field('Parâmetros (JSON)', params),
        h('button', { onclick: async () => {
          let parameters: Record<string, unknown>;
          try { parameters = JSON.parse(params.value || '{}'); } catch { toast('Parâmetros: JSON inválido.', 'error'); return; }
          try {
            const run = await post<Run>(`/api/v1/scenarios/${encodeURIComponent(d.id)}/runs`, { variant: variant?.value ?? null, seed: Number(seed.value), parameters });
            toast(`Execução ${run.id} iniciada.`, 'ok'); void loadRuns();
          } catch (e) { toast((e as Error).message, 'error'); }
        } }, 'Executar')) : h('p', { class: 'muted small' }, 'Seu perfil não inicia cenários.'));
  }

  async function loadRuns() {
    try {
      const runs = await get<Run[]>('/api/v1/scenarios/runs?limit=50');
      runsBox.replaceChildren(table<Run>([
        { key: 'started_at', label: 'Início', render: r => when(r.started_at) }, { key: 'scenario_id', label: 'Cenário' }, { key: 'variant', label: 'Var.', render: r => r.variant ?? '—' },
        { key: 'seed', label: 'Semente', class: 'num' }, { key: 'status', label: 'Estado', render: r => chip(r.status) },
        { key: 'checks', label: 'Verificações', render: r => { const c = checksOf(r); return c.length ? `${c.filter(x => x.passed).length}/${c.length} aprovadas` : '—'; } },
        { key: 'requested_by', label: 'Solicitante', render: r => r.requested_by ?? '—' },
        { key: 'act', label: '', render: r => r.status === 'running' && ctx.can('scenario.run') ? h('button', { class: 'small danger', onclick: async (e: Event) => {
          e.stopPropagation();
          try { await post(`/api/v1/scenarios/runs/${encodeURIComponent(r.id)}/cancel`); toast('Cancelamento solicitado.', 'ok'); void loadRuns(); } catch (err) { toast((err as Error).message, 'error'); }
        } }, 'Cancelar') : null },
      ], runs, detail, 'Nenhuma execução ainda.'));
    } catch (e) { runsBox.replaceChildren(h('p', { class: 'error' }, (e as Error).message)); }
  }

  function detail(r: Run) {
    const checks = checksOf(r);
    modal(`Execução ${r.id}`, h('div', { class: 'detail' },
      h('p', {}, chip(r.status), ` ${r.scenario_id}${r.variant ? ` · variante ${r.variant}` : ''} · semente ${r.seed}`),
      h('div', { class: 'kv' }, h('span', {}, 'Período'), h('b', {}, `${when(r.started_at)} → ${when(r.ended_at)}`)),
      h('div', { class: 'kv' }, h('span', {}, 'Isolamento'), h('b', {}, r.isolation ? Object.entries(r.isolation).map(([k, v]) => `${k}=${v}`).join(' · ') : '—')),
      h('div', { class: 'kv' }, h('span', {}, 'Configuração (sha256)'), h('b', { class: 'mono' }, r.config_sha256?.slice(0, 16) ?? '—')),
      r.error ? h('p', { class: 'error' }, r.error) : null,
      checks.length ? h('h3', {}, 'Verificações') : null,
      checks.length ? h('ul', { class: 'checks' }, ...checks.map(c => h('li', { class: c.passed ? 'pass' : 'fail' }, `${c.passed ? '✓' : '✗'} ${c.name}`,
        c.detail ? h('span', { class: 'muted small' }, ` · ${c.detail}`) : null, c.value !== undefined ? h('span', { class: 'muted small' }, ` · ${typeof c.value === 'number' ? num(c.value, 3) : JSON.stringify(c.value)}`) : null))) : null,
      r.metrics ? h('pre', { class: 'json' }, JSON.stringify(r.metrics, null, 1)) : null));
  }

  void load();
  const t = setInterval(() => void loadRuns(), 5000);
  return () => clearInterval(t);
}
