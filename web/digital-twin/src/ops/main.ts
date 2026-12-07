// ATLAS operations console (Phase 11/12): authenticated, role-aware views over the Gateway's operational
// API. The browser only presents: permissions are enforced by the Gateway on every request, hiding a tab
// is a convenience, never the protection.
import './ops.css';
import { API, ApiError, get, post, setUnauthorizedHandler, type User } from './api';
import { h, ROLE_PT, toast } from './ui';
import { mountOperation } from './views/operation';
import { mountCameras } from './views/cameras';
import { mountAlerts } from './views/alerts';
import { mountHistory } from './views/history';
import { mountReplay } from './views/replay';
import { mountSimulation } from './views/simulation';
import { mountDashboard } from './views/dashboard';
import { mountAdmin } from './views/admin';

export interface Context { user: User; can: (permission: string) => boolean; authMode: string }
type Mount = (root: HTMLElement, ctx: Context) => (() => void) | void;

const VIEWS: { id: string; label: string; permission: string; mount: Mount }[] = [
  { id: 'operacao', label: 'Operação', permission: 'view', mount: mountOperation },
  { id: 'cameras', label: 'Câmeras', permission: 'cameras.read', mount: mountCameras },
  { id: 'alertas', label: 'Alertas', permission: 'alerts.read', mount: mountAlerts },
  { id: 'historico', label: 'Histórico', permission: 'history.read', mount: mountHistory },
  { id: 'replay', label: 'Replay', permission: 'replay.read', mount: mountReplay },
  { id: 'simulacao', label: 'Simulação', permission: 'view', mount: mountSimulation },
  { id: 'indicadores', label: 'Indicadores', permission: 'dashboard.read', mount: mountDashboard },
  { id: 'administracao', label: 'Administração', permission: 'users.manage', mount: mountAdmin },
];

const app = document.getElementById('app')!;
let unmount: (() => void) | void;
let ctx: Context | null = null;

function loginView(message = '') {
  unmount?.(); unmount = undefined; ctx = null;
  const user = h('input', { id: 'login-user', autocomplete: 'username', required: true, maxlength: 64 });
  const pass = h('input', { id: 'login-pass', type: 'password', autocomplete: 'current-password', required: true, maxlength: 256 });
  const error = h('div', { class: 'login-error', role: 'alert' }, message);
  const button = h('button', { type: 'submit' }, 'Entrar');
  const form = h('form', {
    class: 'login-card', onsubmit: async (e: Event) => {
      e.preventDefault(); error.textContent = ''; button.disabled = true;
      try {
        await post('/api/v1/auth/login', { username: user.value.trim(), password: pass.value });
        pass.value = '';
        await start();
      } catch (err) {
        error.textContent = err instanceof ApiError && err.status === 401 ? 'Usuário ou senha inválidos.' : (err as Error).message;
      } finally { button.disabled = false; }
    },
  },
  h('div', { class: 'login-brand' }, h('div', { class: 'mark' }, 'A'), h('div', {}, h('strong', {}, 'ATLAS'), h('small', {}, 'CONSOLE DE OPERAÇÕES'))),
  h('label', { class: 'field' }, h('span', {}, 'Usuário'), user),
  h('label', { class: 'field' }, h('span', {}, 'Senha'), pass),
  error, button,
  h('p', { class: 'login-note' }, 'Sessão protegida por cookie HttpOnly. Contas são criadas por um administrador.'));
  app.replaceChildren(h('div', { class: 'login-page' }, form));
  user.focus();
}

function passwordView(user: User) {
  const current = h('input', { type: 'password', autocomplete: 'current-password', required: true });
  const next = h('input', { type: 'password', autocomplete: 'new-password', required: true, minlength: 10 });
  const again = h('input', { type: 'password', autocomplete: 'new-password', required: true, minlength: 10 });
  const error = h('div', { class: 'login-error', role: 'alert' });
  app.replaceChildren(h('div', { class: 'login-page' }, h('form', {
    class: 'login-card', onsubmit: async (e: Event) => {
      e.preventDefault(); error.textContent = '';
      if (next.value !== again.value) { error.textContent = 'As senhas não conferem.'; return; }
      try { await post('/api/v1/auth/password', { current_password: current.value, new_password: next.value }); toast('Senha alterada.', 'ok'); await start(); }
      catch (err) { error.textContent = (err as Error).message; }
    },
  }, h('h2', {}, `Olá, ${user.display_name}`), h('p', { class: 'login-note' }, 'Defina uma nova senha (mínimo de 10 caracteres) para continuar.'),
  h('label', { class: 'field' }, h('span', {}, 'Senha atual'), current), h('label', { class: 'field' }, h('span', {}, 'Nova senha'), next),
  h('label', { class: 'field' }, h('span', {}, 'Repita a nova senha'), again), error, h('button', { type: 'submit' }, 'Salvar'))));
}

function shell(context: Context) {
  const views = VIEWS.filter(v => context.can(v.permission));
  const content = h('main', { class: 'content', id: 'content' });
  const nav = h('nav', { class: 'tabs', 'aria-label': 'Seções' }, ...views.map(v => h('a', { href: `#${v.id}`, 'data-view': v.id }, v.label)));
  const alertBadge = h('a', { class: 'alert-badge', href: '#alertas', title: 'Alertas ativos', hidden: !context.can('alerts.read') }, '0');
  const roles = context.user.roles.map(r => ROLE_PT[r] ?? r).join(', ');
  app.replaceChildren(h('div', { class: 'shell' },
    h('header', { class: 'topbar' },
      h('div', { class: 'mark' }, 'A'), h('div', { class: 'brand' }, h('strong', {}, 'ATLAS'), h('small', {}, 'CONSOLE DE OPERAÇÕES')),
      nav, h('div', { class: 'spacer' }),
      h('a', { class: 'twin-link', href: './index.html', title: 'Gêmeo digital 3D' }, 'Gêmeo 3D ↗'),
      alertBadge,
      h('div', { class: 'user' }, h('b', {}, context.user.display_name), h('small', {}, context.authMode === 'disabled' ? 'autenticação desativada' : roles)),
      context.authMode !== 'disabled' ? h('button', { class: 'ghost', id: 'logout', onclick: logout }, 'Sair') : null),
    content));
  const route = () => {
    const id = location.hash.slice(1) || views[0]?.id;
    const view = views.find(v => v.id === id) ?? views[0];
    if (!view) { content.replaceChildren(h('p', { class: 'muted' }, 'Seu perfil não tem acesso a nenhuma seção.')); return; }
    nav.querySelectorAll('a').forEach(a => a.classList.toggle('active', a.dataset.view === view.id));
    unmount?.();
    content.replaceChildren();
    unmount = view.mount(content, context);
    document.title = `ATLAS | ${view.label}`;
  };
  window.onhashchange = route;
  route();
  const refreshBadge = async () => {
    if (!context.can('alerts.read') || !ctx) return;
    try {
      const active = await get<{ status: string; severity: string }[]>('/api/v1/alerts/active');
      const open = active.filter(a => a.status === 'OPEN');
      alertBadge.textContent = String(open.length);
      alertBadge.classList.toggle('critical', open.some(a => a.severity === 'CRITICAL'));
      alertBadge.classList.toggle('none', !open.length);
    } catch { /* badge only */ }
  };
  void refreshBadge();
  const timer = setInterval(refreshBadge, 5000);
  const previous = unmount;
  unmount = () => { clearInterval(timer); previous?.(); };
}

async function logout() {
  try { await post('/api/v1/auth/logout'); } catch { /* the cookie is dropped server-side anyway */ }
  loginView('Sessão encerrada.');
}

async function start() {
  try {
    const me = await get<{ user: User; auth_mode: string }>('/api/v1/auth/me');
    if (me.user.must_change_password && me.user.kind === 'user') { passwordView(me.user); return; }
    const perms = new Set(me.user.permissions);
    ctx = { user: me.user, authMode: me.auth_mode, can: p => perms.has(p) || perms.has('*') };
    shell(ctx);
  } catch (err) {
    if (err instanceof ApiError && err.status === 401) loginView();
    else app.replaceChildren(h('div', { class: 'login-page' }, h('div', { class: 'login-card' },
      h('h2', {}, 'Gateway indisponível'), h('p', { class: 'login-note' }, `${(err as Error).message} (${API})`),
      h('button', { onclick: () => void start() }, 'Tentar novamente'))));
  }
}

setUnauthorizedHandler(() => { if (ctx) loginView('Sua sessão expirou ou foi encerrada. Entre novamente.'); });
void start();
