// Alerts: active ones (OPEN / ACKNOWLEDGED, deduplicated with an occurrence count), acknowledgement with
// a comment (acknowledging does NOT resolve: the condition resolves it), detail with evidence, history.
import { API, get, post, query } from '../api';
import type { Context } from '../main';
import { chip, download, field, h, modal, pager, select, severity, table, toast, when, type Column } from '../ui';

interface Alert {
  id: string; severity: string; type: string; message: string; entity_id: string | null; zone_id: string | null; source: string;
  confidence: number | null; evidence: { kind?: string; media_id?: string; source_id?: string; frame_seq?: number }[] | Record<string, unknown> | null; status: string; occurrences: number; created_at: string;
  last_occurrence_at: string; acknowledged_by: string | null; acknowledged_at: string | null; resolved_at: string | null; resolution: string | null;
  [k: string]: unknown;
}
export const ALERT_TYPE_PT: Record<string, string> = {
  corridor_blocked: 'Corredor bloqueado', persistent_visual_obstacle: 'Obstáculo persistente (visão)', mission_blocked: 'Missão bloqueada',
  mission_failed: 'Missão falhou', excessive_waiting: 'Espera excessiva', robot_conflict: 'Conflito entre robôs', camera_disconnected: 'Câmera desconectada',
  telemetry_unavailable: 'Telemetria indisponível', inference_unavailable: 'Inferência indisponível', database_failure: 'Falha do banco operacional',
  storage_failure: 'Falha do armazenamento de mídia', battery_low: 'Bateria simulada baixa', battery_critical: 'Bateria simulada crítica',
  localization_uncertain: 'Localização incerta', calibration_invalid: 'Calibração inválida', no_alternative_route: 'Sem rota alternativa',
};

export function mountAlerts(root: HTMLElement, ctx: Context) {
  const active = h('div', {});
  const historyBox = h('div', {});
  const fStatus = select([['', 'Todos'], ['OPEN', 'Aberto'], ['ACKNOWLEDGED', 'Reconhecido'], ['RESOLVED', 'Resolvido']], '', { 'aria-label': 'Estado' });
  const fSeverity = select([['', 'Todas'], ['CRITICAL', 'Crítico'], ['WARNING', 'Atenção'], ['INFO', 'Informativo']], '', { 'aria-label': 'Severidade' });
  const fType = select([['', 'Todos'], ...Object.entries(ALERT_TYPE_PT)] as [string, string][], '', { 'aria-label': 'Tipo' });
  let offset = 0;
  const limit = 50;
  root.append(h('div', { class: 'stack' },
    h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Alertas ativos'),
      h('span', { class: 'muted small' }, 'Reconhecer registra quem viu; o alerta só é resolvido quando a condição termina.')), active),
    h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Histórico de alertas'),
      h('div', { class: 'filters' }, field('Estado', fStatus), field('Severidade', fSeverity), field('Tipo', fType),
        h('button', { class: 'ghost', onclick: () => download(`/api/v1/alerts${query(filters({ format: 'csv' }))}`, API) }, 'Exportar CSV'))), historyBox)));

  const columns = (actions: boolean): Column<Alert>[] => [
    { key: 'severity', label: 'Severidade', render: a => severity(a.severity) },
    { key: 'type', label: 'Tipo', render: a => ALERT_TYPE_PT[a.type] ?? a.type },
    { key: 'message', label: 'Mensagem' },
    { key: 'entity_id', label: 'Entidade', render: a => a.entity_id ?? a.zone_id ?? '—' },
    { key: 'occurrences', label: 'Ocorr.', class: 'num' },
    { key: 'status', label: 'Estado', render: a => chip(a.status) },
    { key: 'created_at', label: 'Criado', render: a => when(a.created_at) },
    ...(actions ? [{ key: 'act', label: '', render: (a: Alert) => a.status === 'OPEN' && ctx.can('alert.ack')
      ? h('button', { class: 'small', onclick: (e: Event) => { e.stopPropagation(); ack(a); } }, 'Reconhecer') : null }] : []),
  ];

  function filters(extra: Record<string, string> = {}) {
    return { status: fStatus.value, severity: fSeverity.value, type: fType.value, ...extra };
  }

  async function loadActive() {
    try {
      const rows = await get<Alert[]>('/api/v1/alerts/active');
      active.replaceChildren(table(columns(true), rows, detail, 'Nenhum alerta ativo.'));
    } catch (e) { active.replaceChildren(h('p', { class: 'error' }, (e as Error).message)); }
  }
  async function loadHistory() {
    try {
      const r = await get<{ total: number; items: Alert[] }>(`/api/v1/alerts${query({ ...filters(), limit, offset })}`);
      historyBox.replaceChildren(table(columns(false), r.items, detail), pager(r.total, offset, limit, o => { offset = o; void loadHistory(); }));
    } catch (e) { historyBox.replaceChildren(h('p', { class: 'error' }, (e as Error).message)); }
  }

  function ack(a: Alert) {
    const comment = h('textarea', { maxlength: 512, rows: 3, placeholder: 'Comentário (opcional)' });
    modal(`Reconhecer: ${ALERT_TYPE_PT[a.type] ?? a.type}`, h('div', { class: 'form' }, h('p', {}, a.message), field('Comentário', comment),
      h('p', { class: 'muted small' }, 'O alerta continua ativo até a condição terminar.')), [{
      label: 'Reconhecer', run: async () => {
        await post(`/api/v1/alerts/${encodeURIComponent(a.id)}/ack`, comment.value.trim() ? { comment: comment.value.trim() } : {});
        toast('Alerta reconhecido.', 'ok'); void loadActive(); void loadHistory();
      },
    }]);
  }

  async function detail(a: Alert) {
    let full: Alert & { acknowledgements: { username: string; at: string; comment: string | null }[] };
    try { full = await get(`/api/v1/alerts/${encodeURIComponent(a.id)}`); } catch (e) { toast((e as Error).message, 'error'); return; }
    const ev = full.evidence ?? [];
    const items = (Array.isArray(ev) ? ev : [ev]) as { media_id?: unknown; source_id?: unknown }[];
    const media = items.map(x => x.media_id).find((x): x is string => typeof x === 'string') ?? null;
    modal(ALERT_TYPE_PT[full.type] ?? full.type, h('div', { class: 'detail' },
      h('p', {}, severity(full.severity), ' ', chip(full.status), ' ', full.message),
      h('div', { class: 'kv' }, h('span', {}, 'Fonte'), h('b', {}, full.source)),
      h('div', { class: 'kv' }, h('span', {}, 'Entidade / zona'), h('b', {}, full.entity_id ?? full.zone_id ?? '—')),
      h('div', { class: 'kv' }, h('span', {}, 'Ocorrências'), h('b', {}, `${full.occurrences} (última ${when(full.last_occurrence_at)})`)),
      h('div', { class: 'kv' }, h('span', {}, 'Criado'), h('b', {}, when(full.created_at))),
      h('div', { class: 'kv' }, h('span', {}, 'Reconhecido'), h('b', {}, full.acknowledged_at ? `${full.acknowledged_by} · ${when(full.acknowledged_at)}` : '—')),
      h('div', { class: 'kv' }, h('span', {}, 'Resolvido'), h('b', {}, full.resolved_at ? `${when(full.resolved_at)} · ${full.resolution ?? ''}` : '—')),
      full.acknowledgements.length ? h('ul', { class: 'small' }, ...full.acknowledgements.map(k => h('li', {}, `${k.username} · ${when(k.at)}${k.comment ? ` · “${k.comment}”` : ''}`))) : null,
      media ? h('figure', {}, h('img', { class: 'evidence', src: `${API}/api/v1/media/${encodeURIComponent(media)}`, alt: 'Evidência do alerta (quadro anotado da câmera)' }),
        h('figcaption', { class: 'muted small' }, 'Quadro anotado pela percepção no momento do alerta (armazenamento de objetos).')) : null,
      items.length ? h('pre', { class: 'json' }, JSON.stringify(ev, null, 1)) : null));
  }

  fStatus.onchange = fSeverity.onchange = fType.onchange = () => { offset = 0; void loadHistory(); };
  void loadActive(); void loadHistory();
  const t = setInterval(() => void loadActive(), 4000);
  return () => clearInterval(t);
}
