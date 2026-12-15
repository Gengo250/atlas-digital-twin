import type { CampusScene } from './scene';
import { PALETTE } from '../theme/palette';

export interface MiniMark { x: number; y: number; kind: 'robot' | 'forklift' | 'worker' | 'obj' | 'camera'; sel?: boolean; stale?: boolean }

/** ATLAS top view (north up), drawn from the scene's world-frame footprints. */
export class Minimap {
  private readonly ctx: CanvasRenderingContext2D;
  private background: HTMLCanvasElement | null = null;
  constructor(readonly canvas: HTMLCanvasElement) { this.ctx = canvas.getContext('2d')!; }
  private X = (x: number) => (x + 77) / 154 * this.canvas.width;
  private Y = (y: number) => (-y + 58) / 116 * this.canvas.height;

  setScene(scene: CampusScene) {
    const bg = document.createElement('canvas'); bg.width = this.canvas.width; bg.height = this.canvas.height;
    const ctx = bg.getContext('2d')!, X = this.X, Y = this.Y, b = scene.building.interior;
    ctx.fillStyle = PALETTE.ground0; ctx.fillRect(0, 0, bg.width, bg.height);
    ctx.fillStyle = PALETTE.surface2; ctx.fillRect(X(b.x_min), Y(b.y_max), X(b.x_max) - X(b.x_min), Y(b.y_min) - Y(b.y_max));
    ctx.strokeStyle = PALETTE.control; ctx.lineWidth = 2; ctx.strokeRect(X(b.x_min), Y(b.y_max), X(b.x_max) - X(b.x_min), Y(b.y_min) - Y(b.y_max));
    const colours: Record<string, string> = { 'Estante': '#5a5f65', 'Célula de produção': '#9a9ea3', 'Esteira de triagem': '#9a9ea3', 'Mesa de inspeção': '#9a9ea3',
      'Estação de recarga': PALETTE.ok, 'Palete no chão': '#6f6457', 'Escada do mezanino': '#73777d', 'Pilar do mezanino': '#73777d' };
    for (const s of scene.solids) {
      const colour = colours[s.tag]; if (!colour) continue;
      ctx.save(); ctx.translate(X(s.x), Y(s.y)); ctx.rotate(-s.yaw); ctx.fillStyle = colour;
      const w = s.length / 154 * bg.width, h = s.width / 116 * bg.height; ctx.fillRect(-w / 2, -h / 2, w, h); ctx.restore();
    }
    ctx.fillStyle = '#73777d44'; ctx.fillRect(X(50.5), Y(49), X(67.5) - X(50.5), Y(29) - Y(49));
    // Scripted vehicle loops (scene.lanes) are not AMR navigation and are not drawn; the only
    // route on the minimap is the AMR's (draw(), path argument).
    ctx.fillStyle = PALETTE.text2; ctx.font = 'bold 14px sans-serif'; ctx.fillText('N', bg.width - 20, 19);
    this.background = bg;
  }

  /** ``paths``: one planned route per AMR (the selected robot's is drawn brighter). */
  draw(marks: MiniMark[], paths: { path: [number, number][]; sel?: boolean }[] = []) {
    const ctx = this.ctx, X = this.X, Y = this.Y;
    if (this.background) ctx.drawImage(this.background, 0, 0); else ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);
    for (const { path, sel } of paths) {
      if (path.length < 2) continue;
      ctx.strokeStyle = sel ? PALETTE.accentText : PALETTE.accent; ctx.lineWidth = sel ? 2.6 : 2; ctx.setLineDash([4, 3]); ctx.beginPath();
      path.forEach((p, i) => i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1]))); ctx.stroke(); ctx.setLineDash([]);
    }
    for (const p of marks) {
      if (p.kind === 'obj') { ctx.fillStyle = PALETTE.caution; ctx.fillRect(X(p.x) - 2, Y(p.y) - 2, 4, 4); continue; }
      if (p.kind === 'camera') {
        ctx.fillStyle = p.sel ? PALETTE.text : PALETTE.accentText; ctx.beginPath(); ctx.moveTo(X(p.x), Y(p.y) - 4); ctx.lineTo(X(p.x) + 3.5, Y(p.y) + 3); ctx.lineTo(X(p.x) - 3.5, Y(p.y) + 3); ctx.fill();
        if (p.sel) { ctx.strokeStyle = PALETTE.text; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(X(p.x), Y(p.y), 7, 0, Math.PI * 2); ctx.stroke(); }
        continue;
      }
      ctx.beginPath(); ctx.arc(X(p.x), Y(p.y), p.kind === 'robot' ? 4.5 : p.kind === 'forklift' ? 4 : p.sel ? 4.5 : 2.6, 0, Math.PI * 2);
      ctx.fillStyle = p.stale ? PALETTE.muted : p.kind === 'robot' ? PALETTE.worldAmr : p.kind === 'forklift' ? PALETTE.worldForklift : p.sel ? PALETTE.text : PALETTE.worldWorker;
      ctx.fill(); if (p.sel && p.kind !== 'worker') { ctx.strokeStyle = PALETTE.text; ctx.lineWidth = 2; ctx.stroke(); }
    }
  }
}
