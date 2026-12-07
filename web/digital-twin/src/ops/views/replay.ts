// Replay of a recorded session: persisted snapshots played on the browser's own clock, isolated from live
// operation (nothing here sends commands or feeds the live state). Timeline, play/pause, speed, seek, and the
// operational events of the window shown next to the map.
import { get, query } from '../api';
import { CampusMap, type ConnectionShape, type MapFrame, type ZoneShape } from '../map';
import type { Context } from '../main';
import { duration, field, h, num, select, toast, when } from '../ui';

interface Session { id: string; kind: string; started_at: string; ended_at: string | null; snapshots: number; first_snapshot: string | null; last_snapshot: string | null; live: boolean }
interface Snapshot {
  v: number; sim_time: number | null; rtf: number | null;
  entities: [string, string, number, number, number, string, number, number, number | null, string | null, boolean][];
  obstacles: [string, string, number, number, number, number, number][];
  missions: { id: string; robot_id: string; destination: string; status: string; detail: string | null; revision: number | null; route_reason: string | null; path: [number, number][] }[];
  zones: [string, string, string | null][]; objects: [string, string, number, number, number, boolean][];
  restrictions: [string, string, string, string][]; alerts: { open: number; critical: number } | null;
}
interface Frame { seq: number; at: string; sim_time: number | null; state: Snapshot }
interface Ev { event_id: string; event_type: string; entity_id: string | null; observed_at: string; payload: Record<string, unknown> }

const WINDOW = 1200;            // snapshots per request (2 Hz → 10 min)

export function mountReplay(root: HTMLElement, _ctx: Context) {
  const sessionSel = select([], '', { 'aria-label': 'Sessão' });
  const play = h('button', { disabled: true }, '▶ Reproduzir');
  const speed = select([['0.5', '0,5×'], ['1', '1×'], ['2', '2×'], ['5', '5×'], ['10', '10×']], '2', { 'aria-label': 'Velocidade' });
  const slider = h('input', { type: 'range', min: 0, max: 0, value: 0, step: 1, disabled: true, 'aria-label': 'Linha do tempo' });
  const clock = h('div', { class: 'replay-clock' }, '—');
  const mapBox = h('div', { class: 'replay-map' });
  const map = new CampusMap(mapBox);
  const missionsBox = h('div', { class: 'small' });
  const eventsBox = h('ul', { class: 'event-list' });
  root.append(h('div', { class: 'replay' },
    h('section', { class: 'panel' },
      h('div', { class: 'panel-head' }, h('h2', {}, 'Replay'), h('span', { class: 'replay-badge' }, 'REPLAY · NÃO É OPERAÇÃO AO VIVO')),
      h('div', { class: 'filters' }, field('Sessão gravada', sessionSel), play, field('Velocidade', speed)),
      h('div', { class: 'timeline' }, slider, clock), mapBox),
    h('aside', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'No instante')), missionsBox, h('h3', {}, 'Eventos da janela'), eventsBox)));

  let frames: Frame[] = [];
  let events: Ev[] = [];
  let index = 0;
  let playing = false;
  let last = 0;
  let raf = 0;
  let session: Session | null = null;
  let sessions: Session[] = [];

  void Promise.all([get<ZoneShape[]>('/api/v1/occupancy/zones').catch(() => []), get<ConnectionShape[]>('/api/v1/graph/connections').catch(() => [])])
    .then(([z, c]) => map.setGeometry(z, c));

  async function loadSessions() {
    try {
      sessions = (await get<Session[]>('/api/v1/history/sessions?limit=100')).filter(x => x.snapshots > 0);
      sessionSel.replaceChildren(...sessions.map(x => h('option', { value: x.id },
        `${when(x.started_at)} · ${x.kind === 'scenario' ? 'cenário' : 'operação'}${x.live ? ' (sessão atual)' : ''} · ${x.snapshots} registros`)));
      if (sessions.length) void loadSession(sessions[0]!.id);
      else mapBox.append(h('p', { class: 'muted' }, 'Nenhuma sessão com registros de replay.'));
    } catch (e) { toast((e as Error).message, 'error'); }
  }

  async function loadSession(id: string) {
    session = sessions.find(x => x.id === id) ?? null;
    playing = false; play.textContent = '▶ Reproduzir';
    try {
      // the most recent window of the session (older windows: pick a range in Histórico › Trajetórias)
      const range = await get<{ from: string; to: string; snapshots: number }>(`/api/v1/replay/${encodeURIComponent(id)}/range`);
      const start = new Date(Math.max(new Date(range.from).getTime(), new Date(range.to).getTime() - WINDOW * 500)).toISOString();
      const r = await get<{ frames: Frame[] }>(`/api/v1/replay/${encodeURIComponent(id)}/frames${query({ from: start, to: range.to, limit: WINDOW })}`);
      frames = r.frames;
      events = await get<Ev[]>(`/api/v1/replay/${encodeURIComponent(id)}/events${query({ from: start, to: range.to, limit: 2000 })}`);
      slider.max = String(Math.max(0, frames.length - 1)); slider.disabled = play.disabled = !frames.length;
      seek(0);
    } catch (e) { toast((e as Error).message, 'error'); }
  }

  function seek(i: number) {
    index = Math.max(0, Math.min(frames.length - 1, i));
    slider.value = String(index);
    const f = frames[index];
    if (!f) return;
    const st = f.state;
    const zones: Record<string, string> = {};
    for (const [zid, state] of st.zones) zones[zid] = state;
    const frame: MapFrame = {
      entities: st.entities.map(e => ({ id: e[0], type: e[1], x: e[2], y: e[3], yaw: e[4], state: e[5], battery: e[8] })),
      obstacles: st.obstacles.map(o => ({ id: o[0], kind: o[1], x: o[2], y: o[3], yaw: o[4], length: o[5], width: o[6] })),
      objects: st.objects.map(o => ({ id: o[0], class_name: o[1], x: o[2], y: o[3], sigma_m: o[4], blocking: o[5] })),
      zones, restrictions: st.restrictions.map(r => ({ connection: r[1], source: r[2], status: r[3] })),
      missions: st.missions.map(m => ({ robot_id: m.robot_id, path: m.path })),
    };
    map.setFrame(frame);
    const t0 = frames[0] ? new Date(frames[0].at).getTime() : 0;
    clock.textContent = `${when(f.at)} · +${duration((new Date(f.at).getTime() - t0) / 1000)} · t sim ${num(f.sim_time, 1)} s${st.alerts ? ` · alertas abertos ${st.alerts.open}` : ''}`;
    missionsBox.replaceChildren(...(st.missions.length ? st.missions.map(m => h('div', { class: 'kv' }, h('span', {}, `${m.robot_id} → ${m.destination}`),
      h('b', {}, `${m.status}${m.revision ? ` · rota rev. ${m.revision} (${m.route_reason})` : ''}`))) : [h('p', { class: 'muted small' }, 'Sem missões neste instante.')]),
      ...st.entities.filter(e => e[1] === 'amr').map(e => h('div', { class: 'kv' }, h('span', {}, e[0]), h('b', {}, `${e[5]} · bateria ${e[8] === null ? '—' : `${num(e[8], 0)}%`}`))));
    const at = new Date(f.at).getTime();
    const near = events.filter(ev => Math.abs(new Date(ev.observed_at).getTime() - at) < 30000).slice(-40);
    eventsBox.replaceChildren(...near.map(ev => h('li', { class: new Date(ev.observed_at).getTime() <= at ? '' : 'future' },
      h('b', {}, new Date(ev.observed_at).toLocaleTimeString('pt-BR')), ` ${ev.event_type}${ev.entity_id ? ` · ${ev.entity_id}` : ''}`)));
  }

  function tick(t: number) {
    if (!playing) return;
    const f = frames[index], next = frames[index + 1];
    if (!f || !next) { playing = false; play.textContent = '▶ Reproduzir'; return; }
    const gap = (new Date(next.at).getTime() - new Date(f.at).getTime()) / Number(speed.value);
    if (t - last >= Math.min(gap, 2000)) { last = t; seek(index + 1); }
    raf = requestAnimationFrame(tick);
  }

  play.onclick = () => {
    playing = !playing; play.textContent = playing ? '❚❚ Pausar' : '▶ Reproduzir';
    if (playing) { if (index >= frames.length - 1) seek(0); last = performance.now(); raf = requestAnimationFrame(tick); }
  };
  slider.oninput = () => seek(Number(slider.value));
  sessionSel.onchange = () => void loadSession(sessionSel.value);
  void loadSessions();
  return () => { playing = false; cancelAnimationFrame(raf); void session; };
}
