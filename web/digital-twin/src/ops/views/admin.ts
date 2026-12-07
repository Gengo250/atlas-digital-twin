// Administration (ADMIN): users and roles, audit trail, versioned configuration of entities (no geometry: the
// campus scene stays authoritative for positions and shapes) and video sources, model registry (activate /
// roll back a validated model on the perception service).
import { API, get, patch, post, query } from '../api';
import type { Context } from '../main';
import { ROLE_PT, chip, download, field, h, modal, num, select, table, toast, when } from '../ui';

type Row = Record<string, unknown>;

export function mountAdmin(root: HTMLElement, ctx: Context) {
  const sections: [string, string, () => Promise<Node>][] = [
    ['users', 'Usuários', users], ['audit', 'Auditoria', audit], ['entities', 'Entidades', entities],
    ['sources', 'Fontes de vídeo', sources], ['models', 'Modelos de visão', models],
  ];
  const body = h('div', {});
  const bar = h('div', { class: 'subtabs', role: 'tablist' });
  root.append(h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h2', {}, 'Administração')), bar, body));
  const open = async (id: string) => {
    bar.querySelectorAll('button').forEach(b => b.classList.toggle('active', b.dataset.tab === id));
    body.replaceChildren(h('p', { class: 'muted' }, 'Carregando…'));
    try { body.replaceChildren(await sections.find(s => s[0] === id)![2]()); } catch (e) { body.replaceChildren(h('p', { class: 'error' }, (e as Error).message)); }
  };
  for (const [id, label] of sections) bar.append(h('button', { 'data-tab': id, role: 'tab', onclick: () => void open(id) }, label));
  void open('users');

  async function users() {
    const rows = await get<Row[]>('/api/v1/admin/users');
    return h('div', {},
      h('div', { class: 'toolbar' }, h('button', { onclick: createUser }, '+ Novo usuário')),
      table([
        { key: 'username', label: 'Usuário' }, { key: 'display_name', label: 'Nome', render: r => String(r.display_name ?? '—') },
        { key: 'roles', label: 'Perfis', render: r => (r.roles as string[]).map(x => ROLE_PT[x] ?? x).join(', ') },
        { key: 'active', label: 'Situação', render: r => chip(r.active ? 'ACTIVE' : 'disabled') },
        { key: 'must_change_password', label: 'Troca de senha', render: r => (r.must_change_password ? 'pendente' : '—') },
        { key: 'updated_at', label: 'Atualizado', render: r => when(r.updated_at as string) },
      ], rows, editUser));
  }

  function rolesPicker(current: string[] = ['VIEWER']) {
    const boxes = (['ADMIN', 'OPERATOR', 'VIEWER'] as const).map(r => {
      const i = h('input', { type: 'checkbox', value: r, checked: current.includes(r) });
      return { r, i, el: h('label', { class: 'inline' }, i, ` ${ROLE_PT[r]}`) };
    });
    return { el: h('div', { class: 'roles' }, ...boxes.map(b => b.el)), value: () => boxes.filter(b => b.i.checked).map(b => b.r) };
  }

  function createUser() {
    const username = h('input', { maxlength: 64, autocomplete: 'off' });
    const display = h('input', { maxlength: 128 });
    const password = h('input', { type: 'password', minlength: 10, autocomplete: 'new-password' });
    const roles = rolesPicker();
    modal('Novo usuário', h('div', { class: 'form' }, field('Usuário', username), field('Nome de exibição', display),
      field('Senha inicial', password, 'Mínimo 10 caracteres; o usuário troca no primeiro acesso.'), field('Perfis', roles.el)), [{
      label: 'Criar', run: async () => {
        await post('/api/v1/admin/users', { username: username.value.trim(), display_name: display.value.trim() || null, password: password.value, roles: roles.value(), must_change_password: true });
        password.value = ''; toast('Usuário criado.', 'ok'); void open('users');
      },
    }]);
  }

  function editUser(u: Row) {
    const roles = rolesPicker(u.roles as string[]);
    const active = h('input', { type: 'checkbox', checked: !!u.active });
    const reset = h('input', { type: 'password', minlength: 10, autocomplete: 'new-password', placeholder: 'deixe vazio para manter' });
    modal(`Usuário ${u.username}`, h('div', { class: 'form' }, field('Perfis', roles.el), h('label', { class: 'inline' }, active, ' Conta ativa'),
      field('Redefinir senha', reset, 'Encerra as sessões do usuário e exige nova troca.')), [{
      label: 'Salvar', run: async () => {
        await patch(`/api/v1/admin/users/${encodeURIComponent(String(u.id))}`, { roles: roles.value(), active: active.checked, ...(reset.value ? { reset_password: reset.value } : {}) });
        reset.value = ''; toast('Usuário atualizado.', 'ok'); void open('users');
      },
    }]);
  }

  async function audit() {
    const action = h('input', { placeholder: 'ação (ex.: login)', maxlength: 64 });
    const actor = h('input', { placeholder: 'usuário', maxlength: 64 });
    const list = h('div', {});
    let offset = 0;
    const load = async () => {
      const rows = await get<Row[]>(`/api/v1/admin/audit${query({ action: action.value.trim(), actor: actor.value.trim(), limit: 100, offset })}`);
      list.replaceChildren(table([
        { key: 'at', label: 'Quando', render: r => when(r.at as string) }, { key: 'actor_name', label: 'Usuário', render: r => String(r.actor_name ?? '—') },
        { key: 'action', label: 'Ação' }, { key: 'target_type', label: 'Alvo', render: r => `${r.target_type ?? ''} ${r.target_id ?? ''}` },
        { key: 'result', label: 'Resultado', render: r => chip(r.result === 'success' ? 'succeeded' : 'failed') },
        { key: 'detail', label: 'Detalhes', render: r => h('code', { class: 'small' }, JSON.stringify(r.detail ?? {}).slice(0, 100)) }, { key: 'ip', label: 'IP', render: r => String(r.ip ?? '—') },
      ], rows), h('div', { class: 'pager' }, h('button', { class: 'ghost', disabled: !offset, onclick: () => { offset = Math.max(0, offset - 100); void load(); } }, '‹ Anterior'),
        h('button', { class: 'ghost', disabled: rows.length < 100, onclick: () => { offset += 100; void load(); } }, 'Próxima ›')));
    };
    await load();
    return h('div', {}, h('div', { class: 'filters' }, action, actor, h('button', { onclick: () => { offset = 0; void load(); } }, 'Filtrar'),
      h('button', { class: 'ghost', onclick: () => download(`/api/v1/admin/audit${query({ action: action.value.trim(), actor: actor.value.trim(), format: 'csv', limit: 100000 })}`, API) }, 'CSV')),
      h('p', { class: 'muted small' }, 'Registros de auditoria nunca contêm senhas, tokens ou segredos.'), list);
  }

  async function entities() {
    const kind = select([['', 'Todas'], ['station', 'Estações'], ['zone', 'Zonas'], ['camera', 'Câmeras'], ['robot', 'Robôs'], ['charger', 'Carregadores']], '');
    const list = h('div', {});
    const load = async () => {
      const rows = await get<Row[]>(`/api/v1/config/entities${query({ kind: kind.value })}`);
      list.replaceChildren(table([
        { key: 'id', label: 'Id' }, { key: 'kind', label: 'Tipo' }, { key: 'label', label: 'Rótulo', render: r => String(r.label ?? '—') },
        { key: 'active', label: 'Ativa', render: r => (r.active ? 'sim' : 'não') }, { key: 'version', label: 'Versão', class: 'num' },
        { key: 'origin', label: 'Origem' }, { key: 'updated_by', label: 'Alterado por', render: r => String(r.updated_by ?? '—') },
      ], rows, ctx.can('config.write') ? editEntity : undefined));
    };
    kind.onchange = () => void load();
    await load();
    return h('div', {}, h('div', { class: 'filters' }, field('Tipo', kind)),
      h('p', { class: 'muted small' }, 'Posições e geometria vêm da cena do campus (fonte autoritativa) e não são editáveis aqui. Cada alteração gera uma versão.'), list);
  }

  async function editEntity(e: Row) {
    const label = h('input', { value: String(e.label ?? ''), maxlength: 128 });
    const active = h('input', { type: 'checkbox', checked: !!e.active });
    const attrs = h('textarea', { rows: 6 }, JSON.stringify(e.attributes ?? {}, null, 1));
    const hist = await get<Row[]>(`/api/v1/config/history/${encodeURIComponent(String(e.id))}`).catch(() => []);
    modal(`Entidade ${e.id} (versão ${e.version})`, h('div', { class: 'form' }, field('Rótulo', label), h('label', { class: 'inline' }, active, ' Ativa'),
      field('Atributos (JSON, sem geometria)', attrs),
      hist.length ? h('details', {}, h('summary', {}, `Histórico (${hist.length})`), h('pre', { class: 'json' }, JSON.stringify(hist, null, 1))) : null), [{
      label: 'Salvar nova versão', run: async () => {
        let attributes: unknown;
        try { attributes = JSON.parse(attrs.value || '{}'); } catch { toast('Atributos: JSON inválido.', 'error'); return false; }
        await patch(`/api/v1/config/entities/${encodeURIComponent(String(e.id))}`, { version: e.version, changes: { label: label.value, active: active.checked, attributes } });
        toast('Entidade atualizada.', 'ok'); void open('entities');
      },
    }]);
  }

  async function sources() {
    const rows = await get<Row[]>('/api/v1/config/sources');
    return h('div', {},
      ctx.can('config.write') ? h('div', { class: 'toolbar' }, h('button', { onclick: createSource }, '+ Nova fonte física')) : null,
      h('p', { class: 'muted small' }, 'Fontes físicas (arquivo, USB, RTSP, HTTP) precisam de calibração própria antes de gerar posições; credenciais de URL nunca são exibidas.'),
      table([
        { key: 'id', label: 'Id' }, { key: 'kind', label: 'Tipo' }, { key: 'label', label: 'Rótulo', render: r => String(r.label ?? '—') },
        { key: 'config', label: 'Configuração', render: r => h('code', { class: 'small' }, JSON.stringify(r.config ?? {}).slice(0, 100)) },
        { key: 'active', label: 'Ativa', render: r => (r.active ? 'sim' : 'não') }, { key: 'version', label: 'Versão', class: 'num' },
      ], rows, ctx.can('config.write') ? r => void sourceDetail(r) : undefined));
  }

  function createSource() {
    const id = h('input', { maxlength: 64, placeholder: 'ex.: rtsp:doca_a' });
    const kind = select([['rtsp', 'RTSP'], ['http', 'HTTP (MJPEG)'], ['usb', 'USB'], ['file', 'Arquivo de vídeo']], 'rtsp');
    const label = h('input', { maxlength: 128 });
    const target = h('input', { maxlength: 512, placeholder: 'URL, dispositivo (0, /dev/video0) ou caminho do arquivo' });
    modal('Nova fonte de vídeo', h('div', { class: 'form' }, field('Id', id), field('Tipo', kind), field('Rótulo', label), field('Endereço', target,
      'Credenciais em URL são guardadas no banco operacional e nunca retornadas pela API.')), [{
      label: 'Criar', run: async () => {
        const key = kind.value === 'usb' ? 'device' : kind.value === 'file' ? 'path' : 'url';
        await post('/api/v1/config/sources', { id: id.value.trim(), kind: kind.value, label: label.value.trim() || null, config: { [key]: target.value.trim() } });
        toast('Fonte criada (sem calibração: não gera posições até ser calibrada).', 'ok'); void open('sources');
      },
    }]);
  }

  async function sourceDetail(s: Row) {
    const cals = await get<Row[]>(`/api/v1/config/sources/${encodeURIComponent(String(s.id))}/calibrations`).catch(() => []);
    const active = h('input', { type: 'checkbox', checked: !!s.active });
    modal(`Fonte ${s.id}`, h('div', { class: 'form' }, h('label', { class: 'inline' }, active, ' Ativa'),
      h('h3', {}, 'Calibrações'), table([{ key: 'version', label: 'Versão' }, { key: 'method', label: 'Método' }, { key: 'valid', label: 'Válida', render: r => (r.valid ? 'sim' : 'não') },
        { key: 'reprojection_error_px', label: 'Erro (px)', render: r => num(r.reprojection_error_px as number, 2) }, { key: 'active', label: 'Ativa', render: r => (r.active ? 'sim' : '—') }], cals,
      undefined, 'Sem calibração registrada: use vision/scripts/calibrate_camera.py.')), [{
      label: 'Salvar', run: async () => { await patch(`/api/v1/config/sources/${encodeURIComponent(String(s.id))}`, { version: s.version, changes: { active: active.checked } }); toast('Fonte atualizada.', 'ok'); void open('sources'); },
    }]);
  }

  async function models() {
    const rows = await get<Row[]>('/api/v1/models');
    return h('div', {},
      ctx.can('model.activate') ? h('div', { class: 'toolbar' }, h('button', { class: 'ghost', onclick: async () => {
        try { await post('/api/v1/models/rollback'); toast('Modelo anterior reativado.', 'ok'); void open('models'); } catch (e) { toast((e as Error).message, 'error'); }
      } }, 'Reverter para o modelo anterior')) : null,
      h('p', { class: 'muted small' }, 'Só modelos validados podem ser ativados. A seleção usa o conjunto de validação; o conjunto de teste é apenas relatado.'),
      table([
        { key: 'id', label: 'Modelo' }, { key: 'architecture', label: 'Arquitetura' }, { key: 'dataset_version', label: 'Dataset', render: r => String(r.dataset_version ?? '—') },
        { key: 'status', label: 'Estado', render: r => chip(r.status as string) },
        { key: 'metrics', label: 'Validação (mAP50)', render: r => { const m = r.metrics as Record<string, number> | null; return m ? num(m.val_map50 ?? m.map50 ?? null, 3) : '—'; } },
        { key: 'checkpoint_sha256', label: 'sha256', render: r => h('code', { class: 'small' }, String(r.checkpoint_sha256 ?? '').slice(0, 12)) },
        { key: 'activated_at', label: 'Ativado', render: r => when(r.activated_at as string) },
        { key: 'act', label: '', render: r => ctx.can('model.activate') && r.status === 'validated' ? h('button', { class: 'small', onclick: async (e: Event) => {
          e.stopPropagation();
          try { await post(`/api/v1/models/${encodeURIComponent(String(r.id))}/activate`); toast(`Modelo ${r.id} ativado.`, 'ok'); void open('models'); } catch (err) { toast((err as Error).message, 'error'); }
        } }, 'Ativar') : null },
      ], rows, r => modal(`Modelo ${r.id}`, h('pre', { class: 'json' }, JSON.stringify(r, null, 1))), 'Nenhum modelo registrado (vision: ops.cli register-model).'));
  }
}
