// Shared helpers of the Phase 15 LIVE browser tests (camera management and AMR vision; not a test file).
// Everything checked comes from the running services: the perception service's own catalogue and frame headers
// (exposed by the tiles / vision panel as data attributes of what they drew), the Gateway's world state, and the
// trained YOLO26n checkpoint served by vision/scripts/serve_perception.py. Nothing is mocked.
import { expect, request as pwRequest, type APIRequestContext, type Page } from '@playwright/test';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

export const evidence = process.env.ATLAS_P15_EVIDENCE_DIR;
export const API = process.env.VITE_API_URL ?? 'http://127.0.0.1:8000';
export const PERCEPTION = process.env.VITE_PERCEPTION_URL ?? 'http://127.0.0.1:8100';
const credentialsFile = process.env.ATLAS_E2E_CREDENTIALS ?? resolve(dirname(fileURLToPath(import.meta.url)), '../../../.dev-credentials.json');

export const FIXED = ['cam_01', 'cam_02', 'cam_03', 'cam_04', 'cam_05', 'cam_06', 'cam_07', 'cam_08'];
export const ROBOTS = ['amr_01', 'amr_02', 'amr_03'];
/** A free floor point each fixed camera sees inside its effective envelope (vision/atlas_vision/coverage_map.py,
 * current scene) and where the live Gateway accepts a pallet (no permanent structure under its footprint): where the
 * test places a real pallet so the camera has something to detect. */
export const VIEW_POINTS: Record<string, [number, number]> = {
  cam_01: [-61.2, 46.0], cam_02: [38.8, 41.0], cam_03: [-1.2, 45.0], cam_04: [-68.2, -7.0],
  cam_05: [66.8, -7.0], cam_06: [1.8, 14.0], cam_07: [-37.2, -45.0], cam_08: [36.8, -44.0],
};

export type Source = {
  id: string; group: string; label: string; connection_status: string; inference_enabled: boolean; inference: { state: string; scheduled_fps: number };
  settings: Record<string, unknown>; settings_origin: string; settings_version: number | null; robot_id: string | null; camera_id: string | null;
  capture_fps: number; processing: { fps: number }; registered: boolean;
};

export async function credentials() { return JSON.parse(await readFile(credentialsFile, 'utf8')) as Record<string, string>; }

/** An authenticated API context (cookie session) for the Gateway and the perception service. */
export async function apiAs(user: string, password: string): Promise<APIRequestContext> {
  const ctx = await pwRequest.newContext({ extraHTTPHeaders: { Origin: 'http://127.0.0.1:5173' } });
  const r = await ctx.post(`${API}/api/v1/auth/login`, { data: { username: user, password } });
  expect(r.status(), 'login').toBe(200);
  return ctx;
}

export async function login(page: Page, user: string, password: string) {
  await page.goto('/ops.html');
  if (await page.locator('.topbar').isVisible().catch(() => false)) return;
  await page.locator('#login-user').fill(user);
  await page.locator('#login-pass').fill(password);
  await page.getByRole('button', { name: 'Entrar' }).click();
  await expect(page.locator('.topbar')).toBeVisible({ timeout: 15000 });
}
export async function tab(page: Page, label: string) { await page.locator('.tabs a', { hasText: label }).click(); }

export async function sources(api: APIRequestContext): Promise<Source[]> {
  const r = await api.get(`${PERCEPTION}/api/v1/perception/sources`);
  expect(r.status()).toBe(200);
  const body = await r.json();
  return (Array.isArray(body) ? body : body.sources) as Source[];
}
export async function source(api: APIRequestContext, id: string): Promise<Source> {
  return (await (await api.get(`${PERCEPTION}/api/v1/perception/sources/${encodeURIComponent(id)}`)).json()) as Source;
}
export async function world(api: APIRequestContext) { return await (await api.get(`${API}/api/v1/world`)).json(); }

export async function place(api: APIRequestContext, kind: string, x: number, y: number, yaw = 0): Promise<string | null> {
  const r = await api.post(`${API}/api/v1/obstacles`, { data: { kind, x, y, yaw } });
  const body = await r.json();
  return body.accepted ? body.obstacle.id as string : null;
}
export async function remove(api: APIRequestContext, id: string) { await api.delete(`${API}/api/v1/obstacles/${id}`).catch(() => undefined); }

/** Persisted camera settings through the Gateway (the console's own call), with the row's current version. */
export async function saveSettings(api: APIRequestContext, id: string, settings: Record<string, unknown>) {
  const rows = await (await api.get(`${API}/api/v1/config/sources`)).json() as { id: string; version: number }[];
  const row = rows.find(r => r.id === id)!;
  const r = await api.put(`${API}/api/v1/config/sources/${encodeURIComponent(id)}/settings`, { data: { version: row.version, settings } });
  expect(r.status(), await r.text()).toBe(200);
  return r.json();
}

/** Data attributes of a tile (what it drew, from the frame header). */
export async function tileState(page: Page, id: string) {
  return page.locator(`#camera-grid .tile[data-source="${id}"]`).evaluate(el => ({ ...(el as HTMLElement).dataset }));
}

export class Report {
  entries: Record<string, unknown> = {};
  constructor(readonly name: string) {}
  set(key: string, value: unknown) { this.entries[key] = value; }
  async write() {
    await mkdir(evidence!, { recursive: true });
    await writeFile(resolve(evidence!, `${this.name}.json`), JSON.stringify({ written_at: new Date().toISOString(), ...this.entries }, null, 1));
  }
}
export const shot = (page: Page, name: string) => page.screenshot({ path: resolve(evidence!, name) });
