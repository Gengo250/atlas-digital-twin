import { test, expect, type APIRequestContext, type BrowserContext, type Page } from '@playwright/test';
import { mkdir } from 'node:fs/promises';
import {
  API, apiAs, credentials, evidence, FIXED, login, place, remove, Report, ROBOTS, saveSettings, shot, source, sources, tab, tileState,
  VIEW_POINTS, world,
} from './phase15_common';

// Phase 15, LIVE (part 1 of 2): browser tests A–H on the running application — lite runtime with three AMRs and the
// Gateway (operational DB), perception service started with `infrastructure/atlas.sh perception` (no --sources),
// web dev server. Real inference with the trained YOLO26n checkpoint; objects the cameras must detect are real
// engine obstacles placed through the Gateway API and removed afterwards. Screenshots 01–16 and phase15_part1.json
// go to ATLAS_P15_EVIDENCE_DIR. Part 2 (I–L) runs after an application restart: phase15_operations.browser.ts.
test.describe.configure({ mode: 'serial' });
const report = new Report('phase15_part1');
let admin: APIRequestContext;
let context: BrowserContext;          // one session (cookie) shared by the console page and the 3D twin page
let page: Page;
const errors: string[] = [];
const placed: string[] = [];

test.beforeAll(async ({ browser }) => {
  test.skip(!evidence, 'Set ATLAS_P15_EVIDENCE_DIR');
  await mkdir(evidence!, { recursive: true });
  const creds = await credentials();
  admin = await apiAs('admin', creds.admin!);
  context = await browser.newContext({ viewport: { width: 1680, height: 1000 } });
  page = await context.newPage();
  page.on('pageerror', e => errors.push(e.message));
  await login(page, 'admin', creds.admin!);
  await page.evaluate(() => localStorage.removeItem('atlas.cameras.layout.v1'));
});
test.afterAll(async () => {
  if (!evidence) return;
  for (const id of placed.splice(0)) await remove(admin, id);
  report.set('page_errors', errors);
  await report.write();
  await context?.close();
});

async function openCameras() {
  await tab(page, 'Câmeras');
  await expect(page.locator('#camera-summary')).toHaveAttribute('data-registered', '11', { timeout: 30000 });
}
async function openSingle(id: string) {
  const one = page.locator('button[data-layout="1"]');
  if (!(await one.getAttribute('class'))?.includes('on')) await one.click();
  await page.locator(`.source-card[data-source="${id}"] .source-pick`).click();
  await expect(page.locator('#camera-grid')).toHaveAttribute('data-tiles', '1');
  await expect(page.locator(`#camera-grid .tile[data-source="${id}"]`)).toBeVisible();
}
async function waitFrame(id: string, predicate: (s: Record<string, string | undefined>) => boolean, timeout = 45000) {
  await expect.poll(async () => { const s = await tileState(page, id); return s.frameSource === id && predicate(s); }, { timeout, intervals: [500] }).toBe(true);
  return tileState(page, id);
}
/** A pallet on a free point in front of a robot (tries a few distances; the engine refuses occupied places). */
async function palletAhead(robot: string) {
  const w = await world(admin);
  const r = w.entities.find((e: { id: string }) => e.id === robot);
  for (const d of [3.2, 4, 2.6, 5]) {
    const id = await place(admin, 'pallet', r.x + d * Math.cos(r.yaw), r.y + d * Math.sin(r.yaw), r.yaw + Math.PI / 2);
    if (id) { placed.push(id); return { id, at: [r.x + d * Math.cos(r.yaw), r.y + d * Math.sin(r.yaw)], robot: [r.x, r.y, r.yaw] }; }
  }
  return null;
}

test('A — camera registration: 11 simulated cameras (8 fixed, 3 onboard)', async () => {
  await openCameras();
  const summary = page.locator('#camera-summary');
  await expect(summary).toHaveAttribute('data-fixed', '8');
  await expect(summary).toHaveAttribute('data-onboard', '3');
  for (const c of FIXED) await expect(page.locator(`[data-group="fixed"] .source-card[data-source="fixed:${c}"]`)).toBeVisible();
  for (const r of ROBOTS) await expect(page.locator(`[data-group="onboard"] .source-card[data-source="onboard:${r}"]`)).toBeVisible();
  const list = await sources(admin);
  const sim = list.filter(s => s.group === 'fixed' || s.group === 'onboard');
  expect(sim.length).toBe(11);
  expect(new Set(list.map(s => s.id)).size).toBe(list.length);                       // no duplicates
  report.set('A', { registered: sim.length, fixed: sim.filter(s => s.group === 'fixed').length, onboard: sim.filter(s => s.group === 'onboard').length,
    summary: await summary.innerText(), catalogue: list.map(s => ({ id: s.id, label: s.label, connection: s.connection_status, inference: s.inference.state })) });
  await shot(page, '01_all_eleven_registered_cameras.png');
});

test('B — every fixed camera: identity, viewpoint, video, state, real detections', async () => {
  test.setTimeout(900000);
  await openCameras();
  const out: Record<string, unknown> = {};
  for (const [i, cam] of FIXED.entries()) {
    const id = `fixed:${cam}`;
    // The engine refuses a place a worker or a vehicle is walking through: retry, then a 1 m neighbour.
    let obstacle: string | null = null, x = 0, y = 0;
    for (let attempt = 0; attempt < 10 && !obstacle; attempt++) {
      const [dx, dy] = ([[0, 0], [0, 1], [1, 0], [0, -1], [-1, 0]] as const)[attempt % 5]!;
      [x, y] = [VIEW_POINTS[cam]![0] + dx, VIEW_POINTS[cam]![1] + dy];
      obstacle = await place(admin, 'pallet', x, y, 0.3);
      if (!obstacle) await page.waitForTimeout(2000);
    }
    expect(obstacle, `pallet accepted in front of ${cam}`).not.toBeNull();
    placed.push(obstacle!);
    await openSingle(id);
    // On-demand detection for this screen (the persisted setting of the camera is not changed).
    const s0 = await source(admin, id);
    const demand = page.locator('#demand-toggle');
    if (!s0.inference_enabled && !(await demand.isChecked())) await demand.check();
    const st = await waitFrame(id, s => s.ran === 'true' && (s.labels ?? '').split(',').includes('pallet') && s.stale === 'false', 90000);
    await expect(page.locator('#camera-details [data-role="connection"]')).toContainText('Online');
    await expect(page.locator('#inference-state')).toHaveText(/Inferência em execução/, { timeout: 20000 });
    // Viewpoint: the pallet this camera detected projects back onto the floor point where it was placed.
    const items = page.locator('.det-items li', { hasText: 'palete' });
    await expect(items.first()).toBeVisible({ timeout: 20000 });
    const texts = await items.allInnerTexts();
    const est = texts.map(t => /posição estimada \(([-\d,.]+), ([-\d,.]+)\)/.exec(t)).filter(Boolean)
      .map(m => [Number(m![1]!.replace(',', '.')), Number(m![2]!.replace(',', '.'))] as [number, number]);
    const err = est.length ? Math.min(...est.map(([ex, ey]) => Math.hypot(ex - x, ey - y))) : null;
    if (err !== null) expect(err, `${cam}: projected pallet position`).toBeLessThan(2.5);
    out[cam] = { tile: st, placed_at: [x, y], estimated: est, projection_error_m: err, source: { connection: (await source(admin, id)).connection_status },
      details: (await page.locator('#camera-details').innerText()).slice(0, 600) };
    await shot(page, `${String(i + 2).padStart(2, '0')}_${cam}_detection.png`);
    if (await demand.isChecked()) await demand.uncheck();
    await remove(admin, obstacle!);
    placed.splice(placed.indexOf(obstacle!), 1);
  }
  report.set('B', out);
});

test('C, D, E — onboard YOLO26n overlay in the 3D twin for each AMR', async () => {
  test.setTimeout(600000);
  const twin = await context.newPage();
  twin.on('pageerror', e => errors.push(`twin: ${e.message}`));
  await twin.setViewportSize({ width: 1680, height: 1000 });
  await twin.goto('/');
  await expect(twin.locator('body')).toHaveAttribute('data-ready', 'true', { timeout: 90000 });
  await expect(twin.locator('#robotCount')).toHaveText('03', { timeout: 30000 });
  const out: Record<string, unknown> = {};
  for (const [i, robot] of ROBOTS.entries()) {
    const pallet = await palletAhead(robot);
    expect(pallet, `pallet in front of ${robot}`).not.toBeNull();
    await twin.locator('#missionRobot').selectOption(robot);
    await twin.locator('#missionOnboard').click();
    const panel = twin.locator('.vision-panel');
    await expect(panel).toBeVisible({ timeout: 15000 });
    if (!(await panel.locator('[data-v="enable"]').isChecked())) await panel.locator('[data-v="enable"]').check();
    if (i === 0) await panel.locator('[data-v="confidence"]').check();
    // Only this robot's processed frames, with real detections of the pallet in front of it.
    await expect.poll(async () => {
      const d = await panel.evaluate(el => ({ ...(el as HTMLElement).dataset }));
      return d.robot === robot && d.frameRobot === robot && d.frameSource === `onboard:${robot}` && d.ran === 'true' && d.stale === 'false'
        && (d.labels ?? '').split(',').includes('pallet');
    }, { timeout: 90000, intervals: [500] }).toBe(true);
    await expect(panel.locator('[data-v="pill"]')).toHaveText('EXECUTANDO');
    await expect(panel.locator('[data-v="meta"]')).toContainText(`Robô: ${robot}`);
    await expect(twin.locator('canvas.vision-overlay')).toBeVisible();
    const m = JSON.parse((await twin.locator('body').getAttribute('data-metrics')) ?? '{}');
    expect(m.view).toBe('onboard'); expect(m.view_id).toBe(robot);
    out[robot] = { panel: await panel.evaluate(el => ({ ...(el as HTMLElement).dataset })), meta: await panel.locator('[data-v="meta"]').innerText(),
      pallet, onboard_base: m.onboard_base };
    await twin.waitForTimeout(800);
    await twin.screenshot({ path: `${evidence}/${10 + i}_${robot}_3d_onboard_detection.png` });
    await remove(admin, pallet!.id); placed.splice(placed.indexOf(pallet!.id), 1);
  }
  await twin.keyboard.press('Escape');
  await twin.close();
  report.set('C_D_E', out);
});

test('F — camera switching never shows a stale or mismatched frame', async () => {
  await openCameras();
  const sequence = ['onboard:amr_01', 'onboard:amr_02', 'onboard:amr_03', 'fixed:cam_06', 'fixed:cam_02', 'onboard:amr_01'];
  const out: unknown[] = [];
  for (const id of sequence) {
    const t0 = Date.now();
    await openSingle(id);
    const st = await waitFrame(id, s => s.stale === 'false' && !!s.frameId, 30000);
    // Only this source's tile exists; the details panel names it.
    expect(await page.locator('#camera-grid .tile').count()).toBe(1);
    await expect(page.locator('#camera-details .detail-title')).toContainText(id);
    out.push({ id, first_frame_ms: Date.now() - t0, frame: st.frameId, ran: st.ran, frame_source: st.frameSource });
  }
  report.set('F', out);
  await openSingle('onboard:amr_01');
  await shot(page, '13_amr_camera_operations_console.png');
});

test('G — inference controls: labels, backend state, raw video, other cameras unaffected', async () => {
  test.setTimeout(300000);
  await openCameras();
  const id = 'fixed:cam_02';
  await saveSettings(admin, id, { inference_enabled: false });               // known starting point (persisted)
  const before06 = await source(admin, 'fixed:cam_06');
  await openSingle(id);
  if (await page.locator('#demand-toggle').isChecked()) await page.locator('#demand-toggle').uncheck();
  const button = page.locator('#inference-toggle');
  await expect(button).toHaveText('Ativar inferência', { timeout: 20000 });
  await expect(page.locator('#inference-state')).toHaveText('Inferência desativada');
  const raw = await waitFrame(id, s => s.ran === 'false' && s.stale === 'false', 40000);
  await expect(page.locator(`#camera-grid .tile[data-source="${id}"] .tile-badge`)).toHaveText('VÍDEO SEM INFERÊNCIA');
  await shot(page, '14_camera_inference_disabled_raw_video.png');
  await button.click();
  await expect(button).toHaveText('Desativar inferência', { timeout: 20000 });
  await expect.poll(async () => (await source(admin, id)).inference_enabled, { timeout: 15000 }).toBe(true);
  const live = await waitFrame(id, s => s.ran === 'true' && s.stale === 'false', 40000);
  await expect(page.locator('#inference-state')).toHaveText('Inferência em execução', { timeout: 20000 });
  await shot(page, '15_camera_inference_enabled.png');
  await button.click();
  await expect(button).toHaveText('Ativar inferência', { timeout: 20000 });
  await expect.poll(async () => (await source(admin, id)).inference_enabled, { timeout: 15000 }).toBe(false);
  const off = await waitFrame(id, s => s.ran === 'false' || s.overlay !== 'active', 40000);
  const after06 = await source(admin, 'fixed:cam_06');
  expect(after06.inference_enabled).toBe(before06.inference_enabled);
  expect(after06.inference.state).toBe(before06.inference.state === 'starting' ? after06.inference.state : before06.inference.state);
  await saveSettings(admin, id, { inference_enabled: null });                // back to the profile default
  report.set('G', { raw, live, off, cam_06_before: before06.inference, cam_06_after: after06.inference });
});

test('H — four-camera grid: fixed and onboard, independent images, responsive', async () => {
  await openCameras();
  await page.locator('button[data-layout="1"]').click();
  await openSingle('fixed:cam_06');
  for (const id of ['fixed:cam_02', 'onboard:amr_01', 'onboard:amr_02']) await page.locator(`.source-card[data-source="${id}"] .add`).click();
  await expect(page.locator('#camera-grid')).toHaveAttribute('data-tiles', '4');
  const ids = ['fixed:cam_06', 'fixed:cam_02', 'onboard:amr_01', 'onboard:amr_02'];
  const states: Record<string, unknown> = {};
  for (const id of ids) states[id] = await waitFrame(id, s => !!s.frameId && s.stale === 'false', 40000);
  const columns = await page.locator('#camera-grid').evaluate(el => getComputedStyle(el).gridTemplateColumns.split(' ').length);
  expect(columns).toBe(2);
  await shot(page, '16_multi_camera_grid.png');
  await page.setViewportSize({ width: 1100, height: 900 });
  await page.waitForTimeout(1500);
  const narrow: Record<string, unknown> = {};
  for (const id of ids) narrow[id] = await waitFrame(id, s => !!s.frameId, 20000);
  const box = await page.locator('#camera-grid .tile').first().boundingBox();
  expect(box!.width).toBeGreaterThan(150);
  await page.setViewportSize({ width: 1680, height: 1000 });
  report.set('H', { states, columns, narrow_first_tile: box });
});

test('I (part 1) — camera preferences saved before the restart', async () => {
  // CAM-08: target rate and preview quality (inference stays off), checked after the restart (part 2).
  const out = await saveSettings(admin, 'fixed:cam_08', { inference_fps: 2.5, preview_quality: 'low' });
  expect(out.settings).toMatchObject({ inference_fps: 2.5, preview_quality: 'low' });
  await expect.poll(async () => (await source(admin, 'fixed:cam_08')).settings.preview_quality, { timeout: 15000 }).toBe('low');
  report.set('I_part1', { saved: out.settings, version: out.version, perception: out.perception, world_robots: (await world(admin)).robots?.length,
    gateway: API });
  expect(errors).toEqual([]);
});
