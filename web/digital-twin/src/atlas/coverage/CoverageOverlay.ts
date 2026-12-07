// Camera coverage overlay of the 3D twin (Phase 15): the floor map computed by the perception service
// (GET /api/v1/perception/coverage, vision/atlas_vision/coverage_map.py) drawn as thin tiles on the free floor,
// with each fixed camera's viewing direction and effective footprint, and the current footprint of the onboard
// cameras with a recent frame.
//
// Two notions are kept apart, as in the service: GEOMETRIC visibility (the floor point can appear in the image)
// and the detector's EFFECTIVE envelope (where a 0.5 m object would be detected AND localised under the live
// projection rules). Neither is a detection guarantee; the legend says so.
import { boxDyn, segDyn } from '../rig/atlasRig.js';
import { rosToGl } from '../coords';
import type { DynamicBatch } from '../render/InstancedRenderer';

export type CoverageSet = 'all' | 'active';
interface Grid { x0: number; y0: number; nx: number; ny: number; resolution: number; floor: string }
interface SetData { cameras: string[]; geometric_count: string; effective_count: string; floor_geometric: number; floor_effective: number;
  floor_overlap: number; corridor_zones: { full: number; partial: number; none: number } }
interface Payload {
  grid: Grid; sets: Record<CoverageSet, SetData>; note: string; params: Record<string, unknown>;
  cameras: { id: string; label: string; position: number[]; yaw: number; footprint: number[][]; monitoring: boolean; effective_range_m: number }[];
  onboard: { source_id: string; robot_id: string; position: number[]; footprint: number[][] }[];
}
interface Run { x: number; y: number; length: number; cls: Cls }
type Cls = 'none' | 'geometric' | 'effective' | 'overlap';

export const COVERAGE_COLOURS: Record<Cls, string> = { none: '#5d2431', geometric: '#a5782c', effective: '#2f9e62', overlap: '#36d1b6' };
const decode = (b64: string) => Uint8Array.from(atob(b64), c => c.charCodeAt(0));

/** Rows of the grid merged into runs of equal class (a few hundred boxes instead of ~12 000 cells). */
export function coverageRuns(grid: Pick<Grid, 'x0' | 'y0' | 'nx' | 'ny' | 'resolution'>, floor: Uint8Array, geometric: Uint8Array, effective: Uint8Array): Run[] {
  const runs: Run[] = [];
  const cls = (i: number): Cls | null => !floor[i] ? null : effective[i]! >= 2 ? 'overlap' : effective[i]! === 1 ? 'effective' : geometric[i]! > 0 ? 'geometric' : 'none';
  for (let r = 0; r < grid.ny; r++) {
    let start = 0, current: Cls | null = cls(r * grid.nx);
    for (let c = 1; c <= grid.nx; c++) {
      const next = c < grid.nx ? cls(r * grid.nx + c) : null;
      if (next !== current || c === grid.nx) {
        if (current) runs.push({ x: grid.x0 + start * grid.resolution, y: grid.y0 + (r + .5) * grid.resolution, length: (c - start) * grid.resolution, cls: current });
        start = c; current = next;
      }
    }
  }
  return runs;
}

export class CoverageOverlay {
  enabled = false;
  set: CoverageSet = 'all';
  private data: Payload | null = null;
  private runs: Run[] = [];
  private timer: ReturnType<typeof setInterval> | undefined;
  error = '';

  constructor(readonly api: string, private readonly legend: HTMLElement) {}

  async setEnabled(on: boolean) {
    this.enabled = on;
    clearInterval(this.timer);
    this.legend.hidden = !on;
    if (!on) return;
    await this.refresh();
    // Onboard footprints move with the robots and the monitoring set follows the operators' settings.
    this.timer = setInterval(() => void this.refresh(), 4000);
  }

  setSet(set: CoverageSet) { this.set = set; this.rebuild(); }

  async refresh() {
    try {
      const response = await fetch(`${this.api}/api/v1/perception/coverage`, { credentials: 'include', signal: AbortSignal.timeout(30000) });
      if (!response.ok) throw new Error(response.status === 401 || response.status === 403 ? 'sem sessão: entre pelo console de operações' : `HTTP ${response.status}`);
      this.data = await response.json() as Payload; this.error = '';
      this.rebuild();
    } catch (e) { this.error = `Cobertura indisponível: ${(e as Error).message}`; this.renderLegend(); }
  }

  private rebuild() {
    if (!this.data) return;
    const s = this.data.sets[this.set];
    this.runs = coverageRuns(this.data.grid, decode(this.data.grid.floor), decode(s.geometric_count), decode(s.effective_count));
    this.renderLegend();
  }

  private renderLegend() {
    const s = this.data?.sets[this.set];
    const pct = (v: number) => `${(v * 100).toFixed(1).replace('.', ',')}%`;
    const sw = (c: Cls, t: string) => `<span class="cov-row"><i style="background:${COVERAGE_COLOURS[c]}"></i>${t}</span>`;
    this.legend.innerHTML = this.error ? `<span class="vwarn">${this.error}</span>` : !s ? 'Carregando cobertura…' : `
      <div class="cov-sets"><button data-cov="all" class="${this.set === 'all' ? 'active' : ''}">Todas as fixas</button><button data-cov="active" class="${this.set === 'active' ? 'active' : ''}">Monitorando agora (${s === this.data!.sets.active ? s.cameras.length : this.data!.sets.active.cameras.length})</button></div>
      ${sw('overlap', `Alcance efetivo, 2+ câmeras · ${pct(s.floor_overlap)}`)}
      ${sw('effective', `Alcance efetivo do detector · ${pct(s.floor_effective)} do piso livre`)}
      ${sw('geometric', `Só visível geometricamente (fora do alcance efetivo) · ${pct(s.floor_geometric - s.floor_effective)}`)}
      ${sw('none', 'Sem cobertura de câmera fixa')}
      <div class="cov-note">Corredores: ${s.corridor_zones.full} cobertos, ${s.corridor_zones.partial} parciais, ${s.corridor_zones.none} sem cobertura.
      Linhas: direção de visada e área efetiva (≤ ${this.data!.cameras[0]?.effective_range_m ?? 35} m) de cada câmera; contorno ciano: câmeras embarcadas.
      Estimativa por modelo geométrico: não garante detecção (oclusões dinâmicas, iluminação, desempenho do detector).</div>`;
    this.legend.dataset.runs = String(this.runs.length);
    this.legend.dataset.set = this.set;
  }

  draw(batch: DynamicBatch) {
    if (!this.enabled || !this.data) return;
    const res = this.data.grid.resolution;
    for (const r of this.runs) {
      const [x, y, z] = rosToGl(r.x + r.length / 2, r.y, .03);
      boxDyn(batch, x, y, z, r.length - .06, .02, res - .06, COVERAGE_COLOURS[r.cls], 0, r.cls === 'none' ? .15 : .55);
    }
    const ids = new Set(this.data.sets[this.set].cameras);
    for (const c of this.data.cameras) {
      if (!ids.has(c.id)) continue;
      const colour = c.monitoring ? '#7ff5dc' : '#c79bff';
      const [px, py] = c.position as [number, number];
      const [ax, , az] = rosToGl(px, py), [bx, , bz] = rosToGl(px + Math.cos(c.yaw) * 10, py + Math.sin(c.yaw) * 10);
      segDyn(batch, ax, az, bx, bz, .25, .08, colour, .9);
      outline(batch, c.footprint, colour, .2, .07);
    }
    for (const o of this.data.onboard) outline(batch, o.footprint, '#5bf0d3', .15, .09);
  }

  metrics() {
    return { enabled: this.enabled, set: this.set, runs: this.runs.length, cameras: this.data?.sets[this.set].cameras ?? [], onboard: this.data?.onboard.length ?? 0,
      floor_effective: this.data?.sets[this.set].floor_effective ?? null, error: this.error || null };
  }
}

function outline(batch: DynamicBatch, poly: number[][], colour: string, width: number, height: number) {
  for (let i = 0; i < poly.length; i++) {
    const a = poly[i]!, b = poly[(i + 1) % poly.length]!;
    const [ax, , az] = rosToGl(a[0]!, a[1]!), [bx, , bz] = rosToGl(b[0]!, b[1]!);
    segDyn(batch, ax, az, bx, bz, width, height, colour, .8);
  }
}
