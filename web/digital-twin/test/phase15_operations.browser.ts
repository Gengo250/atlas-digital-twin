import { test, expect, type APIRequestContext, type Page } from '@playwright/test';
import { mkdir } from 'node:fs/promises';
import {
  API, apiAs, credentials, evidence, login, PERCEPTION, place, remove, Report, ROBOTS, shot, source, sources, tab, tileState, world,
} from './phase15_common';

// Phase 15, LIVE (part 2 of 2), after the application was restarted (`atlas.sh stop`, `start`, `perception`):
// I (registration and saved preferences survive the restart, onboard overlays still work), the camera coverage
// overlay of the 3D twin, J (three graph missions with perception active), K (persistent obstacle → detection →
// occupancy → visual restriction → route revision → Nav2 execution → alert) and L (camera failure and restoration).
// Screenshots 17–20 and phase15_part2.json go to ATLAS_P15_EVIDENCE_DIR.
test.describe.configure({ mode: 'serial' });
const report = new Report('phase15_part2');
let admin: APIRequestContext;
let page: Page;
let twin: Page;
const errors: string[] = [];
const placed: string[] = [];
const TERMINAL = ['succeeded', 'failed', 'canceled', 'rejected', 'blocked'];
type Mission = { id: string; status: string; destination: string; recoveries: number; detail: string | null;
  route: { revision: number; reason: string; corridors: string[]; closed_connections: string[]; restriction_sources: string[]; replans: number } | null };

test.beforeAll(async ({ browser }) => {
  test.skip(!evidence, 'Set ATLAS_P15_EVIDENCE_DIR');
  await mkdir(evidence!, { recursive: true });
  const creds = await credentials();
  admin = await apiAs('admin', creds.admin!);
  const context = await browser.newContext({ viewport: { width: 1680, height: 1000 } });
  page = await context.newPage();
  page.on('pageerror', e => errors.push(e.message));
  await login(page, 'admin', creds.admin!);
  twin = await context.newPage();
  twin.on('pageerror', e => errors.push(`twin: ${e.message}`));
  await twin.goto('/');
  await expect(twin.locator('body')).toHaveAttribute('data-ready', 'true', { timeout: 90000 });
  await expect(twin.locator('#robotCount')).toHaveText('03', { timeout: 60000 });
});
test.afterAll(async () => {
  if (!evidence) return;
  for (const id of placed.splice(0)) await remove(admin, id);
  await admin.post(`${PERCEPTION}/api/v1/perception/sources/fixed:cam_06/restore`).catch(() => undefined);
  report.set('page_errors', errors);
  await report.write();
});

const mission = async (robot: string): Promise<Mission | null> => (await world(admin)).robots.find((r: { id: string }) => r.id === robot)?.mission ?? null;
const twinMetrics = async () => JSON.parse((await twin.locator('body').getAttribute('data-metrics')) ?? '{}');
async function onboard(robot: string) {
  await twin.locator('#missionRobot').selectOption(robot);
  await twin.locator('#missionOnboard').click();
  const panel = twin.locator('.vision-panel');
  await expect(panel).toBeVisible({ timeout: 15000 });
  if (!(await panel.locator('[data-v="enable"]').isChecked())) await panel.locator('[data-v="enable"]').check();
  await expect.poll(async () => {
    const d = await panel.evaluate(el => ({ ...(el as HTMLElement).dataset }));
    return d.frameRobot === robot && d.frameSource === `onboard:${robot}` && d.ran === 'true' && d.stale === 'false';
  }, { timeout: 90000, intervals: [500] }).toBe(true);
  return panel.evaluate(el => ({ ...(el as HTMLElement).dataset }));
}
async function zone(id: string) {
  const w = await world(admin);
  return (w.occupancy?.zones ?? []).find((z: { id: string }) => z.id === id) ?? null;
}

test('I (part 2) — after the restart: 11 cameras, no duplicates, saved preferences, onboard overlays', async () => {
  test.setTimeout(300000);
  const list = await sources(admin);
  const sim = list.filter(s => s.group === 'fixed' || s.group === 'onboard');
  expect(sim.length).toBe(11);
  expect(new Set(list.map(s => s.id)).size).toBe(list.length);
  const cam08 = await source(admin, 'fixed:cam_08');
  expect(cam08.settings).toMatchObject({ inference_fps: 2.5, preview_quality: 'low' });
  expect(cam08.settings_origin).toBe('gateway');
  const panels: Record<string, unknown> = {};
  for (const r of ROBOTS) panels[r] = await onboard(r);
  await twin.keyboard.press('Escape');
  const health = await (await admin.get(`${PERCEPTION}/api/v1/perception/health`)).json();
  report.set('I_part2', { registered: sim.length, ids: list.map(s => s.id), cam_08: { settings: cam08.settings, origin: cam08.settings_origin,
    version: cam08.settings_version }, onboard: panels, health });
});

test('Coverage overlay of the 3D twin (geometric vs effective)', async () => {
  await twin.locator('label:has(#coverageToggle)').click();
  await expect(twin.locator('#coverageLegend')).toBeVisible();
  await expect.poll(async () => Number(await twin.locator('#coverageLegend').getAttribute('data-runs') ?? 0), { timeout: 90000 }).toBeGreaterThan(50);
  await twin.waitForTimeout(1500);
  const m = await twinMetrics();
  expect(m.coverage?.enabled).toBe(true);
  report.set('coverage_overlay', { metrics: m.coverage, legend: await twin.locator('#coverageLegend').innerText() });
  await twin.screenshot({ path: `${evidence}/17_camera_coverage_overlay.png` });
  await twin.locator('label:has(#coverageToggle)').click();
});

test('K — persistent obstacle: detection → occupancy → visual restriction → route revision → Nav2 → alert', async () => {
  test.setTimeout(900000);
  const robot = 'amr_02', destination = 'production_w';
  // Perception mode `visual`: only camera evidence closes lanes (the default `combined` also closes them from the
  // engine's known obstacles, which would replan before the cameras confirm anything). Restored at the end.
  const modeBefore = (await (await admin.get(`${API}/api/v1/perception/mode`)).json()).mode ?? 'combined';
  expect((await admin.put(`${API}/api/v1/perception/mode`, { data: { mode: 'visual' } })).status()).toBe(200);
  try {
  const r = await admin.post(`${API}/api/v1/missions`, { data: { robot_id: robot, destination, strategy: 'graph' } });
  expect((await r.json()).accepted).toBe(true);
  await expect.poll(async () => (await mission(robot))?.route?.revision ?? 0, { timeout: 30000 }).toBeGreaterThan(0);
  const initial = (await mission(robot))!;
  // Block the spine the robot is about to use, in front of CAM-06 (two pallets across the lane).
  // Runs before J, with the robots on their spawn poses: amr_02 (-5, 0) reaches production_w through a spine.
  const spines = initial.route!.corridors.filter(c => c === 'spine_west' || c === 'spine_east');
  expect(spines.length, `initial route uses a spine monitored by CAM-06: ${initial.route!.corridors.join(', ')}`).toBeGreaterThan(0);
  const spine = spines[0]!;
  const xs = spine === 'spine_west' ? [-2.1, 0.1] : [3.9, 6.1];
  for (const x of xs) { const id = await place(admin, 'pallet', x, 10, 0); expect(id).not.toBeNull(); placed.push(id!); }
  const zoneId = `${spine}#03`;
  await expect.poll(async () => (await zone(zoneId))?.state, { timeout: 90000, intervals: [1000] }).toBe('BLOCKED');
  const w = await world(admin);
  const restriction = (w.restrictions ?? []).find((x: { source: string; zones: string[]; status: string }) => x.source === 'VISUAL_OCCUPANCY'
    && x.zones.includes(zoneId) && x.status === 'ACTIVE');
  expect(restriction, 'visual restriction').toBeTruthy();
  const cam = await source(admin, 'fixed:cam_06');
  // Route revision away from the closed connection, then Nav2 execution to the end.
  await expect.poll(async () => (await mission(robot))?.route?.revision ?? 0, { timeout: 120000 }).toBeGreaterThan(initial.route!.revision);
  const revised = (await mission(robot))!;
  await twin.locator('#missionRobot').selectOption(robot);
  await twin.waitForTimeout(2500);
  await twin.screenshot({ path: `${evidence}/18_visual_blockage_replanning.png` });
  await tab(page, 'Operação');
  await expect(page.locator('.restriction-list')).toContainText(restriction.connection, { timeout: 30000 });
  await page.screenshot({ path: `${evidence}/18b_visual_restriction_operations.png` });
  await expect.poll(async () => (await mission(robot))?.status, { timeout: 600000, intervals: [3000] }).toMatch(/succeeded|failed|blocked|canceled/);
  const final = (await mission(robot))!;
  const alerts = await (await admin.get(`${API}/api/v1/alerts`, { params: { limit: 50 } })).json();
  const items = (Array.isArray(alerts) ? alerts : alerts.items ?? alerts.alerts ?? []) as { type: string; status: string; entity_id: string; zone_id: string | null }[];
  const blockageAlerts = items.filter(a => ['corridor_blocked', 'persistent_visual_obstacle'].includes(a.type));
  report.set('K', { perception_mode: 'visual', mode_restored_to: modeBefore, spine, zone: zoneId, restriction, initial_route: initial.route, revised_route: revised.route, final: { status: final.status, recoveries: final.recoveries,
    route: final.route }, camera: { id: cam.id, inference: cam.inference, processing: cam.processing }, alerts: blockageAlerts.slice(0, 6) });
  expect(final.status).toBe('succeeded');
  expect(revised.route!.corridors).not.toContain(spine === 'spine_west' ? 'spine_west' : 'spine_east');
  expect(revised.route!.restriction_sources).toContain('VISUAL_OCCUPANCY');
  expect(blockageAlerts.length).toBeGreaterThan(0);
  } finally {
    for (const id of placed.splice(0)) await remove(admin, id);
    await admin.put(`${API}/api/v1/perception/mode`, { data: { mode: modeBefore } });
  }
});

test('J — three graph missions with camera monitoring and inference active', async () => {
  test.setTimeout(900000);
  const plan: [string, string][] = [['amr_01', 'pick_south_e1'], ['amr_02', 'charger_03'], ['amr_03', 'pick_south_w2']];
  const before = await (await admin.get(`${PERCEPTION}/api/v1/perception/status`)).json();
  for (const [robot, destination] of plan) {
    const r = await admin.post(`${API}/api/v1/missions`, { data: { robot_id: robot, destination, strategy: 'graph' } });
    const body = await r.json();
    expect(body.accepted, `${robot} → ${destination}: ${body.reason}`).toBe(true);
  }
  await onboard('amr_01');
  const follow: unknown[] = [];
  const t0 = Date.now();
  let done = false;
  while (!done && Date.now() - t0 < 600000) {
    await twin.waitForTimeout(5000);
    const w = await world(admin);
    const m = await twinMetrics();
    const e = w.entities.find((x: { id: string }) => x.id === 'amr_01');
    const panel = await twin.locator('.vision-panel').evaluate(el => ({ ...(el as HTMLElement).dataset }));
    // The twin draws the state of render_sim_time (interpolated, behind the newest world state; far behind when the
    // headless page renders at 1–2 FPS): the lens may be off the current pose by what the robot drove meanwhile.
    const lag = m.render_sim_time !== null && m.render_sim_time !== undefined ? w.simulation.sim_time - m.render_sim_time : null;
    follow.push({ t: Math.round((Date.now() - t0) / 1000), pose_error_m: m.onboard_base ? Math.hypot(m.onboard_base.x - e.x, m.onboard_base.y - e.y) : null,
      render_lag_sim_s: lag,
      frame_robot: panel.frameRobot, ran: panel.ran, stale: panel.stale, detections: panel.detections,
      statuses: Object.fromEntries(w.robots.map((r: { id: string; mission: Mission | null }) => [r.id, r.mission?.status ?? null])) });
    done = plan.every(([robot]) => TERMINAL.includes(w.robots.find((r: { id: string }) => r.id === robot)?.mission?.status));
  }
  const results = Object.fromEntries(await Promise.all(plan.map(async ([robot]) => [robot, await mission(robot)])));
  const after = await (await admin.get(`${PERCEPTION}/api/v1/perception/status`)).json();
  report.set('J', { results, follow, perception_before: before.scheduler, perception_after: after.scheduler, duration_s: (Date.now() - t0) / 1000 });
  for (const [robot] of plan) expect((results[robot] as Mission).status, robot).toBe('succeeded');
  const moving = follow.filter((f: any) => f.pose_error_m !== null);
  // The lens follows its robot: off the current pose by at most what the robot can drive during the render lag
  // (0.6 m/s maximum speed; 0.7 used) plus 1 m.
  for (const f of moving as any[]) expect(f.pose_error_m, `t=${f.t}s, lag ${f.render_lag_sim_s} s`).toBeLessThan(1.0 + 0.7 * Math.abs(f.render_lag_sim_s ?? 0));
  expect(follow.filter((f: any) => f.frame_robot === 'amr_01' && f.ran === 'true').length).toBeGreaterThan(moving.length * .7);
  await twin.keyboard.press('Escape');
});

test('L — camera failure and restoration: availability, stale indication, conservative occupancy', async () => {
  test.setTimeout(300000);
  const id = 'fixed:cam_06';
  await tab(page, 'Câmeras');
  await page.locator('button[data-layout="1"]').click();
  await page.locator(`.source-card[data-source="${id}"] .source-pick`).click();
  await expect.poll(async () => (await tileState(page, id)).stale, { timeout: 30000 }).toBe('false');
  const zonesBefore = (await world(admin)).occupancy.zones.filter((z: { sources: string[] }) => z.sources.includes(id))
    .map((z: { id: string; state: string }) => ({ id: z.id, state: z.state }));
  const fail = await admin.post(`${PERCEPTION}/api/v1/perception/sources/${id}/fail`, { data: { reason: 'Phase 15 E2E: camera unplugged' } });
  expect(fail.status(), await fail.text()).toBe(200);
  await expect(page.locator('#camera-details [data-role="connection"]')).toContainText(/Desconectada|Erro/, { timeout: 30000 });
  await expect.poll(async () => (await tileState(page, id)).stale, { timeout: 30000 }).toBe('true');
  await expect(page.locator(`#camera-grid .tile[data-source="${id}"] .tile-badge`)).toContainText('ÚLTIMO QUADRO HÁ');
  // Conservative occupancy: the zones only this camera covered are not declared free on old evidence.
  await page.waitForTimeout(6000);
  const after = (await world(admin)).occupancy.zones;
  const watched = zonesBefore.map((z: { id: string }) => after.find((x: { id: string }) => x.id === z.id));
  for (const z of watched) expect(z.state, z.id).not.toBe('FREE');
  await expect.poll(async () => {
    const alerts = await (await admin.get(`${API}/api/v1/alerts/active`)).json() as { type: string; entity_id: string }[];
    return alerts.some(a => a.type === 'camera_disconnected' && a.entity_id === id);
  }, { timeout: 60000 }).toBe(true);
  await shot(page, '19_camera_failure_status.png');
  const restore = await admin.post(`${PERCEPTION}/api/v1/perception/sources/${id}/restore`);
  expect(restore.status()).toBe(200);
  await expect(page.locator('#camera-details [data-role="connection"]')).toContainText('Online', { timeout: 30000 });
  await expect.poll(async () => (await tileState(page, id)).stale, { timeout: 30000 }).toBe('false');
  await expect.poll(async () => {
    const alerts = await (await admin.get(`${API}/api/v1/alerts/active`)).json() as { type: string; entity_id: string }[];
    return alerts.some(a => a.type === 'camera_disconnected' && a.entity_id === id);
  }, { timeout: 60000 }).toBe(false);
  await shot(page, '20_camera_reconnection.png');
  report.set('L', { zones_before: zonesBefore, zones_during_failure: watched.map((z: { id: string; state: string }) => ({ id: z.id, state: z.state })),
    restored: await source(admin, id) });
  expect(errors).toEqual([]);
});
