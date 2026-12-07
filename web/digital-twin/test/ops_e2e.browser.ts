import { test, expect, type Page, type APIRequestContext, request as pwRequest } from '@playwright/test';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

// Phase 14 end-to-end flow (30 steps) on the LIVE stack: lite runtime (3 AMRs, Nav2, Gateway with the
// operational database and object store), perception service (atlas.sh perception: every camera registered, CAM-06
// running inference in the standard profile), and the web dev server.
// Users: the development accounts of `ops.cli seed-dev` (admin / operador / visualizador); their passwords
// are read from ATLAS_E2E_CREDENTIALS (JSON file, default <repo>/.dev-credentials.json) and never printed.
// Set ATLAS_E2E_EVIDENCE_DIR to run; a screenshot per step and report.json go there.
const evidence = process.env.ATLAS_E2E_EVIDENCE_DIR;
const API = process.env.VITE_API_URL ?? 'http://127.0.0.1:8000';
const credentialsFile = process.env.ATLAS_E2E_CREDENTIALS ?? resolve(dirname(fileURLToPath(import.meta.url)), '../../../.dev-credentials.json');
const report: { step: number; name: string; ok: boolean; ms: number; note?: string }[] = [];

let step = 0;
async function stepDo(page: Page, name: string, fn: () => Promise<string | void>) {
  step += 1;
  const t0 = Date.now();
  let note: string | void;
  try { note = await fn(); } catch (e) {
    await page.screenshot({ path: resolve(evidence!, `step${String(step).padStart(2, '0')}_FAILED.png`) }).catch(() => undefined);
    report.push({ step, name, ok: false, ms: Date.now() - t0, note: (e as Error).message.slice(0, 300) });
    throw e;
  }
  await page.screenshot({ path: resolve(evidence!, `step${String(step).padStart(2, '0')}.png`) });
  report.push({ step, name, ok: true, ms: Date.now() - t0, ...(note ? { note } : {}) });
}

async function login(page: Page, user: string, password: string) {
  await page.goto('/ops.html');
  await page.locator('#login-user').fill(user);
  await page.locator('#login-pass').fill(password);
  await page.getByRole('button', { name: 'Entrar' }).click();
  await expect(page.locator('.topbar')).toBeVisible({ timeout: 15000 });
}
async function logout(page: Page) { await page.locator('#logout').click(); await expect(page.locator('#login-user')).toBeVisible(); }
async function tab(page: Page, label: string) { await page.locator('.tabs a', { hasText: label }).click(); }

test('LIVE: operations console end-to-end (30 steps)', async ({ page }) => {
  test.skip(!evidence, 'Set ATLAS_E2E_EVIDENCE_DIR');
  test.setTimeout(900000);
  await mkdir(evidence!, { recursive: true });
  const creds = JSON.parse(await readFile(credentialsFile, 'utf8')) as Record<string, string>;
  const errors: string[] = [];
  page.on('pageerror', e => errors.push(e.message));
  await page.setViewportSize({ width: 1600, height: 1000 });
  // A separate API context logged in as operator for world commands that have no UI in the console (obstacles).
  let operatorApi: APIRequestContext | null = null;
  const placed: string[] = [];
  const tempUser = `e2e_${Date.now().toString(36)}`;
  // Destination of the operator's mission: pick_south_e1 (27, 0), or pick_south_w2 when amr_03 already stands there
  // (a mission to the robot's own position has no route and is refused).
  let target = 'pick_south_e1';
  try {
    await stepDo(page, 'login page shown', async () => {
      await page.goto('/ops.html');
      await expect(page.locator('#login-user')).toBeVisible();
    });
    await stepDo(page, 'wrong password refused', async () => {
      await page.locator('#login-user').fill('visualizador');
      await page.locator('#login-pass').fill('senha-errada-123');
      await page.getByRole('button', { name: 'Entrar' }).click();
      await expect(page.locator('.login-error')).toContainText(/inválidos|tentativas/);
    });
    await stepDo(page, 'viewer logs in: no administration tab', async () => {
      await login(page, 'visualizador', creds.visualizador!);
      await expect(page.locator('.tabs a', { hasText: 'Operação' })).toBeVisible();
      await expect(page.locator('.tabs a', { hasText: 'Administração' })).toHaveCount(0);
    });
    await stepDo(page, 'viewer sees no mission form', async () => {
      await expect(page.getByText('Seu perfil não envia missões.')).toBeVisible();
      await expect(page.locator('.robot-card')).toHaveCount(3, { timeout: 20000 });
    });
    await stepDo(page, 'viewer mission request refused by the server (403)', async () => {
      const status = await page.evaluate(async api => (await fetch(`${api}/api/v1/missions`, { method: 'POST', credentials: 'include',
        headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ robot_id: 'amr_02', destination: 'pick_south_w2' }) })).status, API);
      expect(status).toBe(403);
      return `HTTP ${status}`;
    });
    await stepDo(page, 'viewer logs out', async () => { await logout(page); });
    await stepDo(page, 'operator logs in', async () => { await login(page, 'operador', creds.operador!); });
    await stepDo(page, 'operation: map, three AMRs with simulated battery', async () => {
      await expect(page.locator('canvas.campus-map')).toBeVisible();
      await expect(page.locator('.robot-card .battery')).toHaveCount(3, { timeout: 20000 });
      return (await page.locator('.robot-card .battery b').allTextContents()).join(' ');
    });
    await stepDo(page, 'operator sends a graph mission', async () => {
      const form = page.locator('.mission-form');
      const world = await page.evaluate(async api => (await fetch(`${api}/api/v1/world`, { credentials: 'include' })).json(), API) as { entities: { id: string; x: number; y: number }[] };
      const amr = world.entities.find(e => e.id === 'amr_03');
      if (amr && Math.hypot(amr.x - 27, amr.y) < 2) target = 'pick_south_w2';
      await form.locator('select').nth(0).selectOption('amr_03');
      await form.locator('select').nth(1).focus();
      await expect(form.locator('select').nth(1).locator(`option[value="${target}"]`)).toHaveCount(1, { timeout: 10000 });
      await form.locator('select').nth(1).selectOption(target);
      // A mission left active by an earlier run is cancelled from the console first (either answer is fine).
      await form.getByRole('button', { name: 'Cancelar' }).click();
      await expect(page.locator('.toast-item').last()).toContainText(/Missão cancelada|Não cancelada/, { timeout: 15000 });
      const cancelled = await page.locator('.toast-item').last().textContent() ?? '';
      await page.waitForTimeout(1500);
      await form.getByRole('button', { name: 'Enviar missão' }).click();
      await expect(page.locator('.toast-item').last()).toContainText('Missão enviada', { timeout: 15000 });
      return `${cancelled} / ${await page.locator('.toast-item').last().textContent() ?? ''}`;
    });
    await stepDo(page, 'mission visible on the AMR card', async () => {
      await expect(page.locator('.robot-card', { hasText: 'AMR-03' }).locator('.mission-line')).toContainText(target, { timeout: 20000 });
    });
    await stepDo(page, 'cameras: fixed camera stream with calibration', async () => {
      await tab(page, 'Câmeras');
      // Phase 15 console: catalogue cards, one tile per shown camera (its data attributes describe the drawn frame).
      await page.locator('.source-card[data-source="fixed:cam_06"] .source-pick').click();
      const tile = page.locator('#camera-grid .tile[data-source="fixed:cam_06"]');
      await expect(tile).toHaveAttribute('data-frame-source', 'fixed:cam_06', { timeout: 60000 });
      await expect(tile).toHaveAttribute('data-ran', 'true', { timeout: 60000 });
      await expect(page.locator('#camera-details [data-role="calibration"]')).toContainText('válida', { timeout: 20000 });
      const w = await tile.locator('canvas.tile-canvas').evaluate(c => (c as HTMLCanvasElement).width);
      expect(w).toBeGreaterThan(0);
      return `frame width ${w}`;
    });
    await stepDo(page, 'two pallets placed in the camera view (operator API)', async () => {
      // Its own operator session (the page's session is revoked when the operator logs out at step 25).
      operatorApi = await pwRequest.newContext({ baseURL: API, extraHTTPHeaders: { Origin: 'http://127.0.0.1:5173' } });
      const auth = await operatorApi.post('/api/v1/auth/login', { data: { username: 'operador', password: creds.operador } });
      expect(auth.status()).toBe(200);
      for (const x of [-2.1, 0.1]) {
        const r = await operatorApi.post('/api/v1/obstacles', { data: { kind: 'pallet', x, y: 10, yaw: 0 } });
        const body = await r.json();
        expect(body.accepted).toBe(true);
        placed.push(body.obstacle.id);
      }
      await page.waitForTimeout(4000);
      return placed.join(',');
    });
    await stepDo(page, 'cameras show the pallets with world estimates', async () => {
      await expect(page.locator('.det-items')).toContainText('palete', { timeout: 30000 });
      await expect(page.locator('.det-items')).toContainText('posição estimada');
    });
    await stepDo(page, 'operation: zone blocked and restriction listed with its source', async () => {
      await tab(page, 'Operação');
      await expect(page.locator('.zone-list')).toContainText('spine_west#03', { timeout: 40000 });
      await expect(page.locator('.restriction-list')).toContainText('n078--n079', { timeout: 40000 });
      // The camera-confirmed closure (source VISUAL_OCCUPANCY) is active; in visual mode the engine-obstacle one is listed
      // but marked as not used by the planner.
      const visual = page.locator('.restriction-list li', { hasText: 'Ocupação visual' }).first();
      await expect(visual).toContainText('Ativa', { timeout: 40000 });
      return (await page.locator('.restriction-list li').allTextContents()).map(t => t.slice(0, 160)).join(' | ');
    });
    await stepDo(page, 'manual restriction closed from the console', async () => {
      await page.getByRole('button', { name: '+ Restrição manual' }).click();
      const dialog = page.locator('.modal');
      await dialog.locator('select').selectOption({ index: 1 });
      await dialog.locator('input').first().fill('Teste E2E: manutenção do piso');
      await dialog.getByRole('button', { name: 'Fechar conexão' }).click();
      await expect(page.locator('.restriction-list')).toContainText('Restrição manual', { timeout: 10000 });
    });
    await stepDo(page, 'manual restriction reopened', async () => {
      await page.locator('.restriction-list li', { hasText: 'Restrição manual' }).getByRole('button', { name: 'Reabrir' }).click();
      await expect(page.locator('.restriction-list')).not.toContainText('Restrição manual', { timeout: 10000 });
    });
    await stepDo(page, 'alerts: active alert acknowledged (still active)', async () => {
      await tab(page, 'Alertas');
      const first = page.locator('.panel').first().locator('tbody tr', { has: page.getByRole('button', { name: 'Reconhecer' }) }).first();
      await expect(first).toBeVisible({ timeout: 60000 });
      await first.getByRole('button', { name: 'Reconhecer' }).click();
      await page.locator('.modal textarea').fill('Verificado pelo teste E2E');
      await page.locator('.modal').getByRole('button', { name: 'Reconhecer' }).click();
      await expect(page.locator('.panel').first()).toContainText('Reconhecido', { timeout: 10000 });
    });
    await stepDo(page, 'alert detail with acknowledgement', async () => {
      await page.locator('.panel').first().locator('tbody tr', { hasText: 'Reconhecido' }).first().click();
      await expect(page.locator('.modal')).toContainText('Verificado pelo teste E2E');
      await page.locator('.modal').getByRole('button', { name: 'Fechar' }).last().click();
    });
    await stepDo(page, 'history: events', async () => {
      await tab(page, 'Histórico');
      await expect(page.locator('tbody tr').first()).toBeVisible({ timeout: 20000 });
    });
    await stepDo(page, 'history: mission detail', async () => {
      await page.locator('.subtabs button', { hasText: 'Missões' }).click();
      await page.locator('tbody tr').first().click();
      await expect(page.locator('.modal')).toContainText('Estados', { timeout: 10000 });
      await page.locator('.modal').getByRole('button', { name: 'Fechar' }).last().click();
    });
    await stepDo(page, 'history: CSV export downloads', async () => {
      const [download] = await Promise.all([page.waitForEvent('download'), page.getByRole('button', { name: 'CSV' }).click()]);
      const path = resolve(evidence!, 'missions_export.csv');
      await download.saveAs(path);
      const text = await readFile(path, 'utf8');
      expect(text.split('\n')[0]).toContain('robot_id');
      return `${text.split('\n').length - 1} lines`;
    });
    await stepDo(page, 'replay of the recorded session', async () => {
      await tab(page, 'Replay');
      await expect(page.locator('.replay-clock')).not.toHaveText('—', { timeout: 30000 });
      const before = await page.locator('.replay-clock').textContent();
      await page.locator('.timeline input').fill('20');
      await expect(page.locator('.replay-clock')).not.toHaveText(before ?? '');
    });
    await stepDo(page, 'simulation catalogue', async () => {
      await tab(page, 'Simulação');
      await expect(page.locator('.scenario').first()).toBeVisible({ timeout: 15000 });
      await expect(page.locator('.scenario').first().getByRole('button', { name: 'Executar' })).toBeVisible();
    });
    await stepDo(page, 'indicators from persisted records', async () => {
      await tab(page, 'Indicadores');
      await expect(page.locator('.kpi').first()).toBeVisible({ timeout: 20000 });
      return (await page.locator('.kpi').first().textContent()) ?? '';
    });
    await stepDo(page, 'operator logs out, admin logs in', async () => { await logout(page); await login(page, 'admin', creds.admin!); });
    await stepDo(page, 'administration: users', async () => {
      await tab(page, 'Administração');
      await expect(page.locator('tbody')).toContainText('visualizador', { timeout: 10000 });
    });
    await stepDo(page, 'admin creates a user', async () => {
      await page.getByRole('button', { name: '+ Novo usuário' }).click();
      const m = page.locator('.modal');
      await m.locator('input').nth(0).fill(tempUser);
      await m.locator('input').nth(1).fill('Usuário E2E');
      await m.locator('input[type=password]').fill(`E2e-${Math.random().toString(36).slice(2)}-senha`);
      await m.getByRole('button', { name: 'Criar' }).click();
      await expect(page.locator('tbody')).toContainText(tempUser, { timeout: 10000 });
    });
    await stepDo(page, 'admin deactivates the user', async () => {
      await page.locator('tbody tr', { hasText: tempUser }).click();
      await page.locator('.modal input[type=checkbox]').last().uncheck();
      await page.locator('.modal').getByRole('button', { name: 'Salvar' }).click();
      await expect(page.locator('tbody tr', { hasText: tempUser })).toContainText('Desativada', { timeout: 10000 });
    });
    await stepDo(page, 'audit trail without secrets', async () => {
      await page.locator('.subtabs button', { hasText: 'Auditoria' }).click();
      await expect(page.locator('tbody')).toContainText('user_create', { timeout: 10000 });
      const text = await page.locator('.panel').textContent() ?? '';
      for (const secret of Object.values(creds)) expect(text).not.toContain(secret);
    });
    await stepDo(page, 'models registry and perception mode (admin)', async () => {
      await page.locator('.subtabs button', { hasText: 'Modelos de visão' }).click();
      await expect(page.locator('.panel')).toContainText(/Modelo|Nenhum modelo/, { timeout: 10000 });
      await tab(page, 'Operação');
      const mode = page.locator('select[aria-label="Modo de avaliação"]');
      await expect(mode).toBeEnabled({ timeout: 15000 });
      const previous = await mode.inputValue();
      await mode.selectOption('telemetry');
      await expect(page.locator('.toast-item').last()).toContainText('Telemetria');
      await mode.selectOption(previous);
      return `mode restored to ${previous}`;
    });
    expect(errors, errors.join('\n')).toEqual([]);
  } finally {
    // cleanup: obstacles placed by the test; the mission goes on (it ends by itself)
    const cleanup: Record<string, number | string> = {};
    if (operatorApi) {
      for (const id of placed) cleanup[id] = await (operatorApi as APIRequestContext).delete(`/api/v1/obstacles/${id}`).then(r => r.status()).catch(e => String(e));
      await (operatorApi as APIRequestContext).post('/api/v1/auth/logout').catch(() => undefined);
      await (operatorApi as APIRequestContext).dispose();
    }
    await writeFile(resolve(evidence!, 'report.json'), JSON.stringify({ steps: report, page_errors: errors, cleanup, finished: new Date().toISOString() }, null, 1));
  }
});
