// Camera render worker page (camera.html): renders onboard-camera frames on request.
//
// URL parameters: ``channel`` (WebSocket of the requesting service), optional ``gateway`` (HTTP base of
// the Digital Twin Gateway: LIVE mode) and ``scene`` (scene URL when there is no Gateway).
//  * render  {job_id, robot_id, width, height, night, ids, dt, state}: render the given world snapshot
//    (dataset generation drives the lite engine itself and sends its exact state);
//  * capture {job_id, robot_id, width, height, night}: render the newest backend world-state received
//    from the Gateway (LIVE). The frame is stamped with that state's simulation time and sequence.
//    Refused (error reply, no image) when the backend state is not online or the engine's scene differs.
// Reply: one binary message = uint32 LE header length + JSON header + RGBA pixels [+ RGBA instance codes]
// (rows bottom-up), or a JSON {type:'error'} text message.
import { CaptureRenderer, type CaptureState } from './capture';
import { fetchScene, type CampusScene } from '../atlas/scene';
import type { MountedCamera } from '../atlas/cameraPoses';
import { LiveWorld } from '../atlas/live/LiveWorld';

const params = new URLSearchParams(location.search);
const channelUrl = params.get('channel');
const gateway = params.get('gateway');
const token = params.get('token');   // service token (local headless worker started by the perception service)
const status = document.getElementById('status')!;
const say = (text: string) => { status.textContent = text; };

interface Job { type: 'render' | 'capture'; job_id: number; robot_id?: string; camera_id?: string; width: number; height: number; night?: boolean; ids?: boolean;
  dt?: number; state?: CaptureState }

/** The scene from the Gateway, retried until it answers (Phase 15, startup order C: the perception service, which
 * launches this page, may start before the Gateway; the page used to fail once and stay dead). */
async function loadScene(): Promise<CampusScene> {
  if (!gateway) return fetchScene(params.get('scene') ?? '/scene/atlas_campus.scene.json');
  for (let attempt = 1; ; attempt++) {
    try { return await fetchScene(`${gateway}/api/v1/world/scene`, undefined, token); }
    catch (error) {
      say(`waiting for the Gateway scene (attempt ${attempt}): ${(error as Error).message}`);
      await new Promise(r => setTimeout(r, Math.min(10000, 1000 * attempt)));
    }
  }
}
/** Start over (new scene, new channel) a little later: the supervising service expects a connected worker. */
const restart = (why: string) => { say(`${why}: restarting`); setTimeout(() => location.reload(), 2000); };

async function boot() {
  if (!channelUrl) throw new Error('missing channel parameter');
  const scene: CampusScene = await loadScene();
  const mount: MountedCamera = (await (await fetch('/robots/amr.cameras.json', { cache: 'no-cache' })).json()).cameras[0];
  const canvas = document.getElementById('gl') as HTMLCanvasElement;
  const capture = new CaptureRenderer(canvas, scene, mount);
  const gl = capture.instanced.renderer.getContext();
  const info = gl.getExtension('WEBGL_debug_renderer_info');
  const webgl = info ? String(gl.getParameter(info.UNMASKED_RENDERER_WEBGL)) : String(gl.getParameter(gl.RENDERER));
  let live: LiveWorld | null = null;
  if (gateway) {
    const auth = token ? `&token=${encodeURIComponent(token)}` : '';
    live = new LiveWorld(gateway, `${gateway.replace(/^http/, 'ws')}/ws/v1/world?protocol_version=1.0${auth}`); live.start();
  }
  let lastSim: number | null = null;
  const socket = new WebSocket(channelUrl);
  socket.binaryType = 'arraybuffer';
  const reply = (header: Record<string, unknown>, ...buffers: Uint8Array[]) => {
    const head = new TextEncoder().encode(JSON.stringify(header));
    const out = new Uint8Array(4 + head.length + buffers.reduce((n, b) => n + b.length, 0));
    new DataView(out.buffer).setUint32(0, head.length, true); out.set(head, 4);
    let offset = 4 + head.length; for (const b of buffers) { out.set(b, offset); offset += b.length; }
    socket.send(out);
  };
  const fail = (job: Job | null, reason: string) => socket.send(JSON.stringify({ type: 'error', job_id: job?.job_id ?? null, robot_id: job?.robot_id ?? null, camera_id: job?.camera_id ?? null, reason }));
  socket.onopen = () => {
    socket.send(JSON.stringify({ type: 'hello', webgl, mode: gateway ? 'live' : 'jobs', scene_sha256: scene.metadata.scene_sha256,
      static_instances: capture.staticInstanceCount, user_agent: navigator.userAgent }));
    say(`ready · ${webgl}`);
  };
  socket.onclose = event => restart(`channel closed (${event.code})`);
  let sceneMismatch = 0;
  socket.onmessage = event => {
    let job: Job | null = null;
    try {
      job = JSON.parse(String(event.data)) as Job;
      let state: CaptureState, meta: Record<string, unknown> = {};
      if (job.type === 'render') {
        if (!job.state) throw new Error('render job without state');
        state = job.state;
      } else if (job.type === 'capture') {
        const s = live?.latest;
        if (!live || !s) throw new Error('no world state from the Gateway yet');
        if (live.connection !== 'connected' || s.simulation.availability !== 'online' || s.simulation.sim_time === null)
          throw new Error(`backend world state not online (${live.connection}, ${s.simulation.availability})`);
        if (s.simulation.scene_sha256 && s.simulation.scene_sha256 !== scene.metadata.scene_sha256) {
          // The engine was restarted with another scene: reload it (after a few refusals, not on a transient state).
          if (++sceneMismatch === 5) restart('engine scene changed');
          throw new Error('engine scene differs from the loaded scene geometry');
        }
        sceneMismatch = 0;
        state = { entities: s.entities as CaptureState['entities'], obstacles: s.obstacles as CaptureState['obstacles'], sim_time: s.simulation.sim_time };
        meta = { world_sequence: s.sequence, world_session: s.session_id, engine_session: s.simulation.engine_session_id,
          world_timestamp: s.timestamp, server_wall_time: s.server_wall_time };
      } else return;
      const dt = job.dt ?? (lastSim === null ? 0 : Math.max(0, Math.min(.5, state.sim_time - lastSim)));
      lastSim = state.sim_time;
      const options = { width: job.width, height: job.height, night: !!job.night, ids: !!job.ids, dt };
      if (!job.robot_id && !job.camera_id) throw new Error('job names neither robot_id nor camera_id');
      // A fixed industrial camera (camera_id) or a robot's onboard camera (robot_id).
      const frame = job.camera_id ? capture.captureFixed(state, job.camera_id, options) : capture.capture(state, job.robot_id!, options);
      reply({ type: 'frame', job_id: job.job_id, robot_id: job.robot_id ?? null, camera_id: job.camera_id ?? null, source_id: job.camera_id ?? job.robot_id, sim_time: state.sim_time, width: frame.width, height: frame.height,
        rows: 'bottom_up', has_ids: !!frame.ids, instances: frame.instances, camera: frame.camera, base: frame.base,
        render_ms: frame.render_ms, scene_sha256: scene.metadata.scene_sha256, ...meta }, frame.rgb, ...(frame.ids ? [frame.ids] : []));
    } catch (error) {
      fail(job, String((error as Error).message ?? error).slice(0, 300));
    }
  };
}

boot().catch(error => { console.error(error); restart(`failed: ${(error as Error).message}`); });
