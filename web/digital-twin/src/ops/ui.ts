// Small DOM helpers of the operations console (no framework). Every text from the server is inserted
// as text (textContent), never as HTML.

type Child = Node | string | number | null | undefined | false;
type Attrs = Record<string, string | number | boolean | null | undefined | EventListener>;

export function h<K extends keyof HTMLElementTagNameMap>(tag: K, attrs: Attrs = {}, ...children: (Child | Child[])[]): HTMLElementTagNameMap[K] {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === null || v === undefined || v === false) continue;
    if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2), v as EventListener);
    else if (k === 'class') el.className = String(v);
    else if (k in el && typeof v !== 'string') (el as unknown as Record<string, unknown>)[k] = v;
    else el.setAttribute(k, v === true ? '' : String(v));
  }
  for (const c of children.flat()) if (c !== null && c !== undefined && c !== false) el.append(c instanceof Node ? c : String(c));
  return el;
}

export const num = (v: number | null | undefined, d = 1) => v === null || v === undefined || !Number.isFinite(v) ? '—' : v.toFixed(d).replace('.', ',');
export const pct = (v: number | null | undefined, d = 0) => v === null || v === undefined ? '—' : `${num(v * 100, d)}%`;

export function duration(s: number | null | undefined) {
  if (s === null || s === undefined || !Number.isFinite(s)) return '—';
  if (s < 60) return `${num(s, s < 10 ? 1 : 0)} s`;
  if (s < 3600) return `${Math.floor(s / 60)} min ${Math.round(s % 60)} s`;
  return `${Math.floor(s / 3600)} h ${Math.round((s % 3600) / 60)} min`;
}

export function when(iso: string | null | undefined) {
  if (!iso) return '—';
  const d = new Date(iso);
  return Number.isNaN(d.getTime()) ? iso : d.toLocaleString('pt-BR', { dateStyle: 'short', timeStyle: 'medium' });
}

/** datetime-local input value → ISO string with timezone (what the API expects), or ''. */
export function isoFromLocal(value: string) { return value ? new Date(value).toISOString() : ''; }
export function localInput(date: Date) {
  const p = (n: number) => String(n).padStart(2, '0');
  return `${date.getFullYear()}-${p(date.getMonth() + 1)}-${p(date.getDate())}T${p(date.getHours())}:${p(date.getMinutes())}`;
}

const SEVERITY_PT: Record<string, string> = { INFO: 'Informativo', WARNING: 'Atenção', CRITICAL: 'Crítico' };
const STATUS_PT: Record<string, string> = {
  OPEN: 'Aberto', ACKNOWLEDGED: 'Reconhecido', RESOLVED: 'Resolvido',
  pending: 'Pendente', waiting: 'Aguardando', active: 'Em andamento', recovering: 'Recuperando', succeeded: 'Concluída',
  failed: 'Falhou', canceled: 'Cancelada', rejected: 'Recusada', blocked: 'Bloqueada', interrupted: 'Interrompida',
  running: 'Em execução', queued: 'Na fila', completed: 'Concluído', passed: 'Aprovado', cancelled: 'Cancelado', error: 'Erro',
  FREE: 'Livre', OCCUPIED: 'Ocupada', TEMPORARILY_BLOCKED: 'Bloqueio temporário', BLOCKED: 'Bloqueada', STALE: 'Desatualizada', UNKNOWN: 'Desconhecida',
  ACTIVE: 'Ativa', PENDING: 'Pendente', EXPIRED: 'Expirada', CLEARED: 'Liberada', OUT_OF_MODE: 'Fora do modo',
  moving: 'Em movimento', stopped: 'Parado', charging: 'Carregando',
  online: 'Online', offline: 'Offline', stale: 'Atrasado', unknown: 'Desconhecido', connecting: 'Conectando', disabled: 'Desativada',
};
export const SOURCE_PT: Record<string, string> = {
  STATIC_MAP: 'Mapa estático', SIMULATION_OBSTACLE: 'Obstáculo da simulação', VISUAL_OCCUPANCY: 'Ocupação visual',
  MANUAL_RESTRICTION: 'Restrição manual', TEMPORARY_TRAFFIC: 'Tráfego temporário',
};
export const MODE_PT: Record<string, string> = { telemetry: 'Telemetria', visual: 'Visual', combined: 'Combinado' };
export const ROLE_PT: Record<string, string> = { ADMIN: 'Administrador', OPERATOR: 'Operador', VIEWER: 'Visualizador' };

export const statusText = (s: string | null | undefined) => (s ? STATUS_PT[s] ?? s : '—');
export const LABEL_PT: Record<string, string> = { person: 'pessoa', forklift: 'empilhadeira', amr: 'AMR', pallet: 'palete', box: 'caixa', cone: 'cone' };
const label = (k: string) => LABEL_PT[k] ?? k;
const REASON_PT: Record<string, string> = {
  'never observed': 'nunca observada', 'no current coverage': 'sem cobertura atual', 'observed free': 'observada livre',
  'objects unconfirmed: no current coverage': 'objetos não confirmados: sem cobertura atual', 'clearance not yet confirmed': 'liberação ainda não confirmada',
};
// Gateway reasons (zone states, restrictions) in Portuguese; unknown text is shown as received.
export function reasonPt(reason: string | null | undefined): string {
  if (!reason) return '';
  if (REASON_PT[reason]) return REASON_PT[reason];
  let m = /^known obstacle (\w+)$/.exec(reason);
  if (m) return `obstáculo conhecido (${label(m[1]!)})`;
  m = /^visual (\w+)$/.exec(reason);
  if (m) return `detectado por câmera (${label(m[1]!)})`;
  m = /^persistent_obstacle:(\w+)$/.exec(reason);
  if (m) return `obstáculo persistente (${label(m[1]!)})`;
  m = /^stationary_(\w+)(?::\w+)?$/.exec(reason);
  if (m) return `${label(m[1]!)} parado(a)`;
  m = /^moving_(\w+)$/.exec(reason);
  if (m) return `${label(m[1]!)} em movimento`;
  if (reason.startsWith('manual: ')) return `manual: ${reason.slice(8)}`;
  return LABEL_PT[reason] ?? reason;
}
export function chip(text: string | null | undefined, kind = '') {
  return h('span', { class: `chip ${kind || (text ?? '').toLowerCase()}` }, statusText(text));
}
export function severity(s: string) { return h('span', { class: `chip sev-${s.toLowerCase()}` }, SEVERITY_PT[s] ?? s); }

export function toast(message: string, kind: 'ok' | 'error' | 'info' = 'info') {
  const box = document.getElementById('toasts') ?? document.body.appendChild(h('div', { id: 'toasts' }));
  const el = h('div', { class: `toast-item ${kind}`, role: kind === 'error' ? 'alert' : 'status' }, message);
  box.appendChild(el);
  setTimeout(() => el.classList.add('out'), 4200);
  setTimeout(() => el.remove(), 4700);
}

export function modal(title: string, body: Node, actions: { label: string; kind?: string; run: () => Promise<boolean | void> | boolean | void }[] = []) {
  const close = () => back.remove();
  const buttons = actions.map(a => h('button', {
    class: a.kind ?? '', onclick: async () => {
      try { if ((await a.run()) !== false) close(); } catch (e) { toast((e as Error).message, 'error'); }
    },
  }, a.label));
  const back = h('div', { class: 'modal-back', onclick: (e: Event) => { if (e.target === back) close(); } },
    h('div', { class: 'modal', role: 'dialog', 'aria-modal': 'true', 'aria-label': title },
      h('div', { class: 'modal-head' }, h('h3', {}, title), h('button', { class: 'ghost', 'aria-label': 'Fechar', onclick: close }, '✕')),
      h('div', { class: 'modal-body' }, body),
      h('div', { class: 'modal-actions' }, ...buttons, h('button', { class: 'ghost', onclick: close }, actions.length ? 'Cancelar' : 'Fechar'))));
  document.body.appendChild(back);
  back.querySelector<HTMLElement>('input,select,textarea,button')?.focus();
  return close;
}

export interface Column<T> { key: string; label: string; render?: (row: T) => Child | Child[]; class?: string }
export function table<T extends Record<string, unknown>>(columns: Column<T>[], rows: T[], onRow?: (row: T) => void, empty = 'Nenhum registro.') {
  if (!rows.length) return h('div', { class: 'empty' }, empty);
  return h('div', { class: 'table-wrap' }, h('table', {},
    h('thead', {}, h('tr', {}, ...columns.map(c => h('th', { class: c.class ?? '' }, c.label)))),
    h('tbody', {}, ...rows.map(r => {
      const tr = h('tr', { class: onRow ? 'clickable' : '' }, ...columns.map(c => {
        const v = c.render ? c.render(r) : (r[c.key] as Child);
        return h('td', { class: c.class ?? '' }, ...(Array.isArray(v) ? v : [v ?? '—']));
      }));
      if (onRow) { tr.tabIndex = 0; tr.onclick = () => onRow(r); tr.onkeydown = e => { if (e.key === 'Enter') onRow(r); }; }
      return tr;
    }))));
}

export function pager(total: number | null, offset: number, limit: number, go: (offset: number) => void) {
  const page = Math.floor(offset / limit) + 1, pages = total === null ? null : Math.max(1, Math.ceil(total / limit));
  return h('div', { class: 'pager' },
    h('button', { class: 'ghost', disabled: offset <= 0, onclick: () => go(Math.max(0, offset - limit)) }, '‹ Anterior'),
    h('span', {}, pages ? `Página ${page} de ${pages} · ${total} registros` : `Página ${page}`),
    h('button', { class: 'ghost', disabled: pages !== null && page >= pages, onclick: () => go(offset + limit) }, 'Próxima ›'));
}

export function field(label: string, input: HTMLElement, hint?: string) {
  return h('label', { class: 'field' }, h('span', {}, label), input, hint ? h('small', {}, hint) : null);
}
export function select(options: [string, string][], value = '', attrs: Attrs = {}) {
  const s = h('select', attrs, ...options.map(([v, l]) => h('option', { value: v }, l)));
  s.value = value;
  return s;
}

export function bars(data: Record<string, number>, unit = '', labels: Record<string, string> = {}) {
  const entries = Object.entries(data);
  if (!entries.length) return h('div', { class: 'empty' }, 'Sem dados no período.');
  const max = Math.max(...entries.map(([, v]) => v), 1e-9);
  return h('div', { class: 'bars' }, ...entries.map(([k, v]) => h('div', { class: 'bar-row' },
    h('span', { class: 'bar-label', title: k }, labels[k] ?? k),
    h('span', { class: 'bar-track' }, h('i', { style: `width:${(100 * v / max).toFixed(1)}%` })),
    h('b', {}, `${num(v, Number.isInteger(v) ? 0 : 1)}${unit}`))));
}

export function kpi(label: string, value: string, note = '') {
  return h('div', { class: 'kpi' }, h('div', { class: 'kpi-value' }, value), h('div', { class: 'kpi-label' }, label), note ? h('small', {}, note) : null);
}

export function download(path: string, base: string) {
  // Same-site link: the HttpOnly session cookie goes with it; the server checks the permission.
  const a = h('a', { href: base + path, download: '' });
  document.body.appendChild(a); a.click(); a.remove();
}
