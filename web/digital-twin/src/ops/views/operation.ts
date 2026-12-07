// Live operation: campus map, AMRs (state, simulated battery, mission and route), occupancy and graph
// restrictions with their sources, perception evaluation mode. Live state comes from the world-state
// WebSocket of the Gateway (the same one the 3D twin uses); commands go through the authenticated REST API.
import type { WorldState, WorldEntity, RobotNavigation } from '../../core/types/world-state';
import { API, ApiError, LiveSocket, del, get, post, put, wsUrl } from '../api';
import { CampusMap, type ConnectionShape, type MapFrame, type ZoneShape } from '../map';
import type { Context } from '../main';
import { MODE_PT, SOURCE_PT, chip, duration, field, h, modal, num, reasonPt, select, statusText, toast } from '../ui';

const ROUTE_REASON: Record<string, string> = {
  initial: 'rota inicial', resume: 'retomada', obstacle: 'obstáculo conhecido', navigation_failed: 'falha do Nav2',
  visual_occupancy: 'ocupação detectada por câmera', manual: 'restrição manual',
};
// Graph closures the router uses in each evaluation mode (world/restrictions.py CLOSING): the others stay listed.
const CLOSING: Record<string, string[]> = { telemetry: ['SIMULATION_OBSTACLE', 'MANUAL_RESTRICTION'], visual: ['VISUAL_OCCUPANCY', 'MANUAL_RESTRICTION'],
  combined: ['SIMULATION_OBSTACLE', 'VISUAL_OCCUPANCY', 'MANUAL_RESTRICTION'] };
const WAITING: Record<string, string> = { station: 'estação ocupada', corridor: 'corredor estreito em uso', robot: 'cedendo a outro veículo', person: 'pessoa à frente' };

// Mission destinations come from the scene (the authoritative station catalogue); the world state only
// carries the stations that are currently reserved.
interface SceneStation { id: string; label?: string; kind?: string; zone?: string }
const KIND_PT: Record<string, string> = { charging: 'recarga', pickup: 'coleta', dropoff: 'entrega' };

export function mountOperation(root: HTMLElement, ctx: Context) {
  let stations: SceneStation[] = [];
  let fillDestinations = () => {};
  const mapBox = h('section', { class: 'panel map-panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Mapa operacional'),
    h('div', { class: 'legend' },
      h('span', {}, h('i', { class: 'sw free' }), 'livre'), h('span', {}, h('i', { class: 'sw occupied' }), 'ocupada'),
      h('span', {}, h('i', { class: 'sw blocked' }), 'bloqueada'), h('span', {}, h('i', { class: 'sw stale' }), 'desatualizada'),
      h('span', {}, h('i', { class: 'ln visual' }), 'restrição visual'), h('span', {}, h('i', { class: 'ln sim' }), 'obstáculo da simulação'),
      h('span', {}, h('i', { class: 'ln manual' }), 'restrição manual'))));
  const map = new CampusMap(mapBox, { fit: true });
  const status = h('div', { class: 'conn-line' }, 'Conectando…');
  const robots = h('div', { class: 'robot-list' });
  const restrictions = h('div', {});
  const zones = h('div', {});
  const perception = h('div', {});
  const side = h('aside', { class: 'side' },
    h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'AMRs'), status), robots,
      ctx.can('mission.write') ? missionForm() : h('p', { class: 'muted' }, 'Seu perfil não envia missões.')),
    h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Percepção e ocupação')), perception, zones),
    h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Restrições do grafo'),
      ctx.can('restriction.write') ? h('button', { class: 'small', onclick: () => void closeDialog() }, '+ Restrição manual') : null), restrictions));
  // The live operation fills the viewport below the top bar: map and side column get their own heights
  // (the side column scrolls), so a long zone list never stretches the map (ops.css, "operation").
  root.classList.add('fill');
  root.parentElement?.classList.add('fill-viewport');
  root.append(h('div', { class: 'operation' }, mapBox, side));

  let state: WorldState | null = null;
  let connections: ConnectionShape[] = [];
  let cameras: MapFrame['cameras'] = [];
  void Promise.all([get<ZoneShape[]>('/api/v1/occupancy/zones').catch(() => []), get<ConnectionShape[]>('/api/v1/graph/connections').catch(() => []),
    fetch(`${API}/api/v1/world/scene`, { credentials: 'include' }).then(r => r.ok ? r.json() : null).catch(() => null)])
    .then(([z, c, scene]) => {
      connections = c; map.setGeometry(z, c);
      const cams = (scene?.cameras ?? scene?.scene?.cameras ?? []) as { id: string; position: number[]; yaw: number }[];
      cameras = cams.map(k => ({ id: k.id, x: k.position[0] ?? 0, y: k.position[1] ?? 0, yaw: k.yaw }));
      stations = (scene?.stations ?? scene?.scene?.stations ?? []) as SceneStation[];
      fillDestinations();
    });
  map.onPick = (id, kind) => {
    if (kind === 'entity') { map.selected = id; map.draw(); }
    else if (kind === 'connection' && ctx.can('restriction.write')) void closeDialog(id);
  };

  function missionForm() {
    const robot = select([['amr_01', 'AMR-01'], ['amr_02', 'AMR-02'], ['amr_03', 'AMR-03']], 'amr_01', { 'aria-label': 'Robô' });
    const dest = select([], '', { 'aria-label': 'Destino' });
    const strategy = select([['graph', 'Grafo operacional'], ['direct', 'Direto (Nav2)']], 'graph', { 'aria-label': 'Estratégia' });
    const fill = () => {
      if (dest.options.length || !stations.length) return;
      for (const s of stations) dest.append(h('option', { value: s.id }, `${s.label ?? s.id} · ${KIND_PT[s.kind ?? ''] ?? s.kind ?? ''} (${s.id})`));
    };
    fillDestinations = fill;
    const send = h('button', { onclick: async () => {
      fill();
      try {
        const r = await post<{ accepted: boolean; reason: string | null }>('/api/v1/missions', { robot_id: robot.value, destination: dest.value, strategy: strategy.value });
        toast(r.accepted ? `Missão enviada: ${robot.value} → ${dest.value}` : `Missão recusada: ${r.reason}`, r.accepted ? 'ok' : 'error');
      } catch (e) { toast((e as ApiError).status === 409 ? `Missão recusada: ${(e as Error).message}` : (e as Error).message, 'error'); }
    } }, 'Enviar missão');
    const cancel = h('button', { class: 'secondary', onclick: async () => {
      try { const r = await del<{ accepted: boolean; reason: string | null }>(`/api/v1/missions/${robot.value}`); toast(r.accepted ? 'Missão cancelada.' : `Não cancelada: ${r.reason}`, r.accepted ? 'ok' : 'error'); }
      catch (e) { toast((e as ApiError).status === 409 ? `Não cancelada: ${(e as Error).message}` : (e as Error).message, 'error'); }
    } }, 'Cancelar');
    dest.addEventListener('focus', fill); robot.addEventListener('focus', fill);
    return h('div', { class: 'mission-form' }, robot, dest, strategy, send, cancel);
  }

  async function closeDialog(connection = '') {
    const conn = select(connections.map(c => [c.id, c.id] as [string, string]), connection);
    const reason = h('input', { maxlength: 200, placeholder: 'Ex.: manutenção do piso', required: true });
    const minutes = h('input', { type: 'number', min: 1, max: 1440, placeholder: 'sem prazo' });
    modal('Fechar conexão do grafo', h('div', { class: 'form' },
      field('Conexão', conn), field('Motivo', reason), field('Expira em (min)', minutes, 'Vazio: até ser reaberta manualmente.'),
      h('p', { class: 'muted' }, 'Missões em andamento que usam esta conexão são replanejadas; novas missões a evitam.')), [{
      label: 'Fechar conexão', kind: 'danger', run: async () => {
        if (!reason.value.trim()) { toast('Informe o motivo.', 'error'); return false; }
        await post('/api/v1/restrictions', { connection: conn.value, reason: reason.value.trim(), expires_s: minutes.value ? Number(minutes.value) * 60 : null });
        toast(`Conexão ${conn.value} fechada.`, 'ok');
      },
    }]);
  }

  // Interactive blocks (mode select, Reabrir buttons) are rebuilt only when what they show changes: rebuilding
  // them on every world frame closes an open dropdown and makes clicks land on detached elements.
  const shown = new WeakMap<HTMLElement, string>();
  function update(el: HTMLElement, signature: string, build: () => (Node | null)[]) {
    if (shown.get(el) === signature) return;
    shown.set(el, signature);
    el.replaceChildren(...build().filter((n): n is Node => n !== null));
  }

  function render() {
    if (!state) return;
    const s = state;
    const amrs = s.entities.filter(e => e.type === 'amr');
    robots.replaceChildren(...amrs.map(e => robotCard(e, s.robots.find(r => r.id === e.id))));
    const occ = s.occupancy;
    const mode = occ?.mode ?? 'combined';
    const avail = occ?.perception as string | undefined;
    update(perception, JSON.stringify([mode, avail, occ?.unknown_zones, (occ?.sources ?? []).map(src => [src.id, src.status])]), () => {
    const modeSel = select(Object.entries(MODE_PT) as [string, string][], mode, { disabled: !ctx.can('perception.config'), 'aria-label': 'Modo de avaliação' });
    modeSel.onchange = async () => {
      try { await put('/api/v1/perception/mode', { mode: modeSel.value }); toast(`Modo de avaliação: ${MODE_PT[modeSel.value]}`, 'ok'); }
      catch (e) { toast((e as Error).message, 'error'); modeSel.value = mode; }
    };
    return [
      h('div', { class: 'kv' }, h('span', {}, 'Modo de avaliação'), modeSel),
      h('p', { class: 'muted small' }, mode === 'telemetry' ? 'Somente obstáculos conhecidos pela simulação fecham conexões.'
        : mode === 'visual' ? 'Somente a ocupação detectada pelas câmeras fecha conexões (obstáculos da simulação não são usados pelo planejador).'
          : 'Obstáculos da simulação e ocupação visual fecham conexões; cada restrição mantém sua fonte.'),
      sourceBlock(occ?.sources ?? []),
      h('div', { class: 'kv' }, h('span', {}, 'Percepção'), chip(avail ?? 'unknown')),
      h('div', { class: 'kv' }, h('span', {}, 'Zonas sem observação'), h('b', {}, String(occ?.unknown_zones ?? '—')))];
    });
    const notFree = (occ?.zones ?? []).filter(z => z.state !== 'FREE');
    // FREE only describes the part of a zone some camera sees: zones seen in part are listed as blind-spot risks.
    const partial = (occ?.zones ?? []).filter(z => z.state === 'FREE' && z.partial_coverage);
    const pct = (c: number | null | undefined) => (c === null || c === undefined ? '—' : `${num(c * 100, 0)}%`);
    // Count of listed zones per state (presentation only: the states come from the Gateway as they are).
    const byState = new Map<string, number>();
    for (const z of notFree) byState.set(z.state, (byState.get(z.state) ?? 0) + 1);
    update(zones, JSON.stringify([(occ?.zones ?? []).length, notFree.map(z => [z.id, z.state, z.reason, z.sources, num(z.available_width_m)]),
      partial.map(z => [z.id, Math.round((z.coverage ?? 0) * 10)])]), () => [
      notFree.length ? h('div', { class: 'zone-summary' }, h('span', { class: 'muted small' }, `Zonas fora de "livre" (${notFree.length}):`),
        ...[...byState].map(([st, n]) => h('span', { class: 'zone-count' }, chip(st), h('b', {}, String(n))))) : null,
      notFree.length ? h('ul', { class: 'zone-list' }, ...notFree.map(z => h('li', {},
        h('div', { class: 'zone-head' }, chip(z.state), h('b', {}, z.id)),
        h('div', { class: 'muted small zone-detail' }, `${reasonPt(z.reason)} · ${(z.sources ?? []).join(', ')} · largura livre ${num(z.available_width_m)} m`))))
        : h('p', { class: 'muted small' }, `${(occ?.zones ?? []).length} zonas observadas, todas livres.`),
      ...(partial.length ? [h('p', { class: 'muted small', title: 'Livre só na parte vista pelas câmeras: um obstáculo no ponto cego não é detectado.' },
        `Cobertura parcial (livre só na parte visível): ${partial.slice(0, 8).map(z => `${z.id} ${pct(z.coverage)}`).join(', ')}${partial.length > 8 ? ` e mais ${partial.length - 8}` : ''}`)] : [])]);
    const rs = s.restrictions ?? [];
    // The expiry countdown is shown at 5 s resolution so the list is not rebuilt on every frame.
    const expiresIn = (r: (typeof rs)[number]) => r.expires_wall ? Math.max(0, Math.ceil((r.expires_wall - Date.now() / 1000) / 5) * 5) : null;
    const used = (r: (typeof rs)[number]) => r.status !== 'ACTIVE' || (CLOSING[mode] ?? []).includes(r.source);
    update(restrictions, JSON.stringify([mode, rs.map(r => [r.source, r.connection, r.status, r.reason, r.confidence, expiresIn(r)])]), () => [rs.length ? h('ul', { class: 'restriction-list' }, ...rs.map(r => h('li', {},
      h('span', { class: `src src-${r.source.toLowerCase()}` }, SOURCE_PT[r.source] ?? r.source), h('b', {}, r.connection), used(r) ? chip(r.status) : chip('OUT_OF_MODE', 'stale'),
      h('div', { class: 'muted small' }, `${used(r) ? '' : `não usada pelo planejador no modo ${MODE_PT[mode] ?? mode} · `}${reasonPt(r.reason)}${r.confidence !== null && r.confidence !== undefined ? ` · confiança ${num(r.confidence * 100, 0)}%` : ''}${r.expires_wall ? ` · expira em ${duration(expiresIn(r))}` : ''}`),
      r.source === 'MANUAL_RESTRICTION' && ctx.can('restriction.write') ? h('button', { class: 'small ghost', onclick: async () => {
        try { await del(`/api/v1/restrictions/${encodeURIComponent(r.connection)}`); toast(`Conexão ${r.connection} reaberta.`, 'ok'); } catch (e) { toast((e as Error).message, 'error'); }
      } }, 'Reabrir') : null)))
      : h('p', { class: 'muted small' }, 'Nenhuma conexão restrita.')]);
    const zoneStates: Record<string, string> = {};
    for (const z of occ?.zones ?? []) zoneStates[z.id] = z.state;
    map.setFrame({
      entities: s.entities.map(e => ({ id: e.id, type: e.type, x: e.x, y: e.y, yaw: e.yaw, state: e.state, battery: e.battery?.percent })),
      obstacles: s.obstacles.map(o => ({ id: o.id, kind: o.kind, x: o.x, y: o.y, yaw: o.yaw, length: o.length, width: o.width })),
      objects: (occ?.objects ?? []).filter(o => !o.telemetry_robot).map(o => ({ id: o.id, class_name: o.class_name, x: o.x, y: o.y, sigma_m: o.sigma_m, blocking: o.blocking })),
      zones: zoneStates,
      restrictions: rs.filter(used).map(r => ({ connection: r.connection, source: r.source, status: r.status })),
      missions: s.robots.filter(r => r.mission?.route || r.path.length).map(r => ({
        robot_id: r.id, path: (r.mission?.route?.path ?? r.path) as [number, number][], previous: (r.mission?.route?.previous_path ?? []) as [number, number][] })),
      cameras,
    });
  }

  // Video sources as compact badges grouped by kind (fixed / onboard / other), each coloured by its status
  // with the status in words in its tooltip and accessible name, plus a count per status.
  function sourceBlock(sources: { id: string; status: string }[]) {
    if (!sources.length) return h('div', { class: 'kv' }, h('span', {}, 'Fontes de vídeo'), h('b', {}, 'nenhuma'));
    const counts = new Map<string, number>();
    for (const src of sources) counts.set(src.status, (counts.get(src.status) ?? 0) + 1);
    const groups: [string, string, { id: string; status: string }[]][] = [['fixed:', 'Fixas', []], ['onboard:', 'Embarcadas', []], ['', 'Outras', []]];
    for (const src of [...sources].sort((a, b) => a.id.localeCompare(b.id, undefined, { numeric: true }))) {
      (groups.find(([prefix]) => prefix && src.id.startsWith(prefix)) ?? groups[2]!)[2].push(src);
    }
    return h('div', { class: 'op-sources' },
      h('div', { class: 'op-sources-head' }, h('span', {}, 'Fontes de vídeo'),
        h('span', { class: 'op-sources-counts' }, ...[...counts].map(([st, n]) => h('span', { class: 'zone-count' }, chip(st), h('b', {}, String(n)))))),
      ...groups.filter(([, , list]) => list.length).map(([prefix, label, list]) => h('div', { class: 'op-source-group' },
        h('span', { class: 'op-source-label' }, label),
        h('div', { class: 'op-source-badges' }, ...list.map(src => {
          const text = `${src.id} (${statusText(src.status)})`;
          return h('span', { class: `op-source-badge ${src.status.toLowerCase()}`, title: text, 'aria-label': text },
            h('i', { class: 'dot' }), prefix ? src.id.slice(prefix.length) : src.id);
        })))));
  }

  function robotCard(e: WorldEntity, nav: RobotNavigation | undefined) {
    const b = e.battery;
    const m = nav?.mission;
    const route = m?.route;
    const level = b?.level ?? 'ok';
    return h('div', { class: `robot-card ${map.selected === e.id ? 'selected' : ''}`, onclick: () => { map.selected = e.id; render(); } },
      h('div', { class: 'robot-head' }, h('b', {}, e.id.replace('amr_', 'AMR-')), chip(e.state, e.state),
        h('span', { class: 'muted small' }, `(${num(e.x)}, ${num(e.y)}) · ${num(Math.abs(e.speed), 2)} m/s`)),
      b ? h('div', { class: `battery ${level}`, title: 'Bateria simulada (modelo do motor, tempo de simulação)' },
        h('span', { class: 'battery-track' }, h('i', { style: `width:${b.percent}%` })),
        h('b', {}, `${num(b.percent, 0)}%`),
        h('span', { class: 'muted small' }, b.charging ? `carregando · cheia em ${duration(b.remaining_s)}` : `autonomia ${duration(b.remaining_s)}`))
        : h('div', { class: 'muted small' }, 'Bateria: sem dados do motor'),
      m ? h('div', { class: 'mission-line' }, chip(m.status), h('span', {}, ` → ${m.destination}`),
        m.waiting_for ? h('span', { class: 'muted small' }, ` · ${WAITING[m.waiting_for] ?? m.waiting_for}${m.waiting_on ? ` (${m.waiting_on})` : ''}`) : null,
        route ? h('div', { class: 'muted small' }, `Rota rev. ${route.revision} (${ROUTE_REASON[route.reason] ?? route.reason}) · ${num(route.distance_m)} m`
          + `${route.restriction_sources?.length ? ` · fontes: ${route.restriction_sources.map(x => SOURCE_PT[x] ?? x).join(', ')}` : ''}`
          + `${m.distance_remaining_m !== null ? ` · faltam ${num(m.distance_remaining_m)} m` : ''}`) : null,
        m.detail ? h('div', { class: 'muted small' }, m.detail) : null)
        : h('div', { class: 'muted small' }, 'Sem missão.'));
  }

  const socket = new LiveSocket<WorldState>(wsUrl(API, '/ws/v1/world'), msg => { state = msg; render(); }, st => {
    status.textContent = st === 'online' ? 'ao vivo' : st === 'unauthorized' ? 'sem permissão' : st === 'connecting' ? 'conectando…' : 'desconectado';
    status.className = `conn-line ${st}`;
  });
  socket.start();
  return () => { socket.stop(); root.classList.remove('fill'); root.parentElement?.classList.remove('fill-viewport'); };
}
