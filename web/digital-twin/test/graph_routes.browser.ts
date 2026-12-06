import { test, expect, type Page } from '@playwright/test';
import { mkdir, writeFile } from 'node:fs/promises';
import { resolve } from 'node:path';

// LIVE, Phase 8.2: missions sent from the ATLAS mission panel travel on the operational route the
// backend selected on the campus graph. The panel names the route and the overlay draws exactly the
// backend's route (Mission.route); nothing is computed in the browser.
// Needs the lite twin + Gateway (3 robots). Set TWIN_ROUTE_EVIDENCE_DIR to run.
const evidence = process.env.TWIN_ROUTE_EVIDENCE_DIR;
const API = process.env.VITE_API_URL ?? 'http://127.0.0.1:8000';
const MISSIONS: [string, string][] = [['amr_01', process.env.TWIN_ROUTE_A ?? 'pick_south_e1'], ['amr_02', process.env.TWIN_ROUTE_B ?? 'charger_03'],
  ['amr_03', process.env.TWIN_ROUTE_C ?? 'pick_south_w2']];

type Route = { revision: number; algorithm: string; corridors: string[]; narrow_corridors: string[]; path: number[][]; waypoints: number[][];
  blocking_obstacles?: string[] };
type World = { robots: { id: string; mission: { id: string; strategy: string; status: string; route: Route | null } | null }[] };
async function world(): Promise<World> { return await (await fetch(`${API}/api/v1/world`)).json() as World; }
async function metrics(page: Page) { return JSON.parse((await page.locator('body').getAttribute('data-metrics')) ?? '{}'); }

test('LIVE: graph missions from the panel, backend routes on the overlay', async ({ page }) => {
  test.skip(!evidence, 'Set TWIN_ROUTE_EVIDENCE_DIR');
  test.setTimeout(600000);
  await mkdir(evidence!, { recursive: true });
  const errors: string[] = [];
  page.on('pageerror', e => errors.push(e.message));
  await page.setViewportSize({ width: 1600, height: 900 });
  await page.goto('/');
  await expect(page.locator('body')).toHaveAttribute('data-ready', 'true', { timeout: 60000 });
  await expect(page.locator('#robotCount')).toHaveText('03', { timeout: 30000 });
  const report: Record<string, unknown> = { missions: {} };
  for (const [robot, target] of MISSIONS) {
    await page.locator('#missionRobot').focus();
    await page.locator('#missionRobot').selectOption(robot);
    await page.locator('#missionTarget').selectOption(target);
    await page.locator('#missionSend').click();
    await expect.poll(async () => (await world()).robots.find(r => r.id === robot)?.mission?.route?.revision ?? 0,
      { timeout: 30000 }).toBeGreaterThan(0);
    const m = (await world()).robots.find(r => r.id === robot)!.mission!;
    expect(m.strategy).toBe('graph');
    await expect(page.locator('#missionStatus')).toContainText('Rota operacional', { timeout: 10000 });
    for (const c of m.route!.corridors) await expect(page.locator('#missionStatus')).toContainText(c);
    (report.missions as Record<string, unknown>)[robot] = { target, route: m.route, panel: await page.locator('#missionStatus').innerText() };
  }
  await page.waitForTimeout(4000);
  await page.screenshot({ path: resolve(evidence!, 'graph_routes_overview.png') });
  for (const [robot] of MISSIONS) {
    await page.locator('#missionRobot').focus();
    await page.locator('#missionRobot').selectOption(robot);
    await page.waitForTimeout(1500);
    await page.screenshot({ path: resolve(evidence!, `graph_route_${robot}.png`) });
  }
  // Replan shown in ATLAS: a pallet on amr_01's route inside a narrow corridor 15–60 m ahead (not the
  // one it is in) closes that lane; the panel shows the new revision and what it avoids.
  const scene = await (await fetch(`${API}/api/v1/world/scene`)).json() as { navigation: { corridors: { id: string; centre: number[]; size: number[] }[] } };
  const boxes = scene.navigation.corridors.map(c => ({ id: c.id, x0: c.centre[0]! - c.size[0]! / 2, x1: c.centre[0]! + c.size[0]! / 2,
    y0: c.centre[1]! - c.size[1]! / 2, y1: c.centre[1]! + c.size[1]! / 2 }));
  const inside = (b: typeof boxes[number], x: number, y: number) => b.x0 <= x && x <= b.x1 && b.y0 <= y && y <= b.y1;
  let placed: { id: string } | null = null;
  for (let attempt = 0; attempt < 90 && !placed; attempt++) {
    const w = await (await fetch(`${API}/api/v1/world`)).json() as World & { entities: { id: string; x: number; y: number }[] };
    const route = w.robots.find(r => r.id === 'amr_01')!.mission?.route;
    const e = w.entities.find(x => x.id === 'amr_01')!;
    if (route) {
      let travelled = 0, last = [e.x, e.y];
      const start = route.path.reduce((best, p, i) => Math.hypot(p[0]! - e.x, p[1]! - e.y) < Math.hypot(route.path[best]![0]! - e.x, route.path[best]![1]! - e.y) ? i : best, 0);
      outer: for (let i = start; i + 1 < route.path.length; i++) {
        const [ax, ay] = route.path[i]!, [bx, by] = route.path[i + 1]!, n = Math.max(1, Math.floor(Math.hypot(bx! - ax!, by! - ay!) / .5));
        for (let k = 0; k < n; k++) {
          const x = ax! + (bx! - ax!) * k / n, y = ay! + (by! - ay!) * k / n;
          travelled += Math.hypot(x - last[0]!, y - last[1]!); last = [x, y];
          if (travelled < 15 || travelled > 60) continue;
          if (!boxes.some(b => route.narrow_corridors.includes(b.id) && inside(b, x, y) && !inside(b, e.x, e.y))) continue;
          const reply = await (await fetch(`${API}/api/v1/obstacles`, { method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ kind: 'pallet', x: +x.toFixed(2), y: +y.toFixed(2), yaw: Math.abs(bx! - ax!) < Math.abs(by! - ay!) ? 0 : Math.PI / 2 }) })).json() as { accepted: boolean; obstacle?: { id: string } };
          if (reply.accepted) { placed = reply.obstacle!; break outer; }
        }
      }
    }
    if (!placed) await page.waitForTimeout(1000);
  }
  report.obstacle = placed;
  if (placed) {
    await expect.poll(async () => (await world()).robots.find(r => r.id === 'amr_01')?.mission?.route?.revision ?? 0, { timeout: 60000 }).toBeGreaterThan(1);
    await page.locator('#missionRobot').focus();
    await page.locator('#missionRobot').selectOption('amr_01');
    await expect(page.locator('#missionStatus')).toContainText('rev. 2', { timeout: 10000 });
    await expect(page.locator('#missionStatus')).toContainText(`evitando ${placed.id}`);
    await page.waitForTimeout(1500);
    await page.screenshot({ path: resolve(evidence!, 'graph_route_amr_01_replanned.png') });
    await page.getByRole('button', { name: 'Acompanhar AMR' }).click();
    await page.waitForTimeout(3000);
    await page.screenshot({ path: resolve(evidence!, 'graph_route_amr_01_replanned_follow.png') });
    await page.keyboard.press('Escape');
    await page.waitForTimeout(1500);
    report.replanned_route = (await world()).robots.find(r => r.id === 'amr_01')!.mission!.route;
  }
  // Responsiveness while three AMRs drive graph routes: frame metrics and API latency.
  const samples: unknown[] = [];
  for (let i = 0; i < 10; i++) {
    const t0 = performance.now(); await world(); const apiMs = performance.now() - t0;
    samples.push({ ...(await metrics(page)), api_ms: Math.round(apiMs) });
    await page.waitForTimeout(3000);
  }
  report.samples = samples;
  // Cancellation from the panel while driving: Nav2 goal cancelled, the mission shows it, its route is
  // no longer drawn.
  await page.locator('#missionRobot').focus();
  await page.locator('#missionRobot').selectOption('amr_03');
  const before = (await world()).robots.find(r => r.id === 'amr_03')?.mission;
  if (!before || !['pending', 'active', 'recovering'].includes(before.status)) {
    await page.locator('#missionTarget').selectOption(process.env.TWIN_ROUTE_CANCEL ?? 'charger_04');
    await page.locator('#missionSend').click();
  }
  await expect.poll(async () => (await world()).robots.find(r => r.id === 'amr_03')?.mission?.status, { timeout: 30000 }).toBe('active');
  await page.waitForTimeout(8000);
  await page.screenshot({ path: resolve(evidence!, 'graph_route_amr_03_before_cancel.png') });
  await page.locator('#missionCancel').click();
  await expect.poll(async () => (await world()).robots.find(r => r.id === 'amr_03')?.mission?.status, { timeout: 30000 }).toBe('canceled');
  await expect(page.locator('#missionStatus')).toContainText('Missão cancelada', { timeout: 10000 });
  await page.waitForTimeout(1500);
  await page.screenshot({ path: resolve(evidence!, 'graph_route_amr_03_canceled.png') });
  if (placed) await fetch(`${API}/api/v1/obstacles/${placed.id}`, { method: 'DELETE' });
  report.page_errors = errors;
  await writeFile(resolve(evidence!, 'graph_routes_report.json'), JSON.stringify(report, null, 1));
  expect(errors).toEqual([]);
});
