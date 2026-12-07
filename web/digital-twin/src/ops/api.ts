// HTTP/WebSocket client of the operations console. Sessions are HttpOnly cookies set by the Gateway
// (POST /api/v1/auth/login): this code never sees or stores a token. The API must be reached on the
// same host name as this page (127.0.0.1 vs localhost) for the SameSite=Lax cookie to be sent.

export const API: string = import.meta.env.VITE_API_URL || `${location.protocol}//${location.hostname}:8000`;
export const PERCEPTION: string = import.meta.env.VITE_PERCEPTION_URL || `${location.protocol}//${location.hostname}:8100`;
export const wsUrl = (base: string, path: string) => base.replace(/^http/, 'ws') + path;

export interface User {
  id: string | null; username: string; display_name: string; roles: string[]; kind: string; permissions: string[];
  must_change_password: boolean;
}

export class ApiError extends Error {
  constructor(readonly status: number, message: string) { super(message); }
}

const STATUS_TEXT: Record<number, string> = {
  401: 'Sessão expirada ou não autenticada: entre novamente.',
  403: 'Seu perfil não tem permissão para esta ação.',
  404: 'Não encontrado.',
  409: 'Conflito com o estado atual.',
  422: 'Dados inválidos.',
  429: 'Muitas tentativas: aguarde e tente novamente.',
  503: 'Serviço indisponível no momento.',
};

let onUnauthorized: (() => void) | null = null;
export function setUnauthorizedHandler(fn: () => void) { onUnauthorized = fn; }

export async function request<T = unknown>(method: string, path: string, body?: unknown, base = API): Promise<T> {
  let response: Response;
  try {
    response = await fetch(base + path, {
      method, credentials: 'include', signal: AbortSignal.timeout(20000),
      headers: body !== undefined ? { 'Content-Type': 'application/json' } : undefined,
      body: body !== undefined ? JSON.stringify(body) : undefined,
    });
  } catch {
    throw new ApiError(0, 'Sem conexão com o servidor.');
  }
  if (!response.ok) {
    let detail = '';
    try {
      const data = await response.json();
      // Command rejections (409) are CommandResult bodies: their `reason` is the Gateway's explanation.
      detail = typeof data.reason === 'string' && data.reason ? data.reason
        : typeof data.detail === 'string' ? data.detail
        : Array.isArray(data.detail) ? data.detail.map((d: { msg?: string; loc?: unknown[] }) => `${(d.loc ?? []).slice(1).join('.')}: ${d.msg}`).join('; ') : '';
    } catch { /* not JSON */ }
    if (response.status === 401 && path !== '/api/v1/auth/login' && onUnauthorized) onUnauthorized();
    throw new ApiError(response.status, detail || STATUS_TEXT[response.status] || `Erro ${response.status}`);
  }
  if (response.status === 204) return undefined as T;
  const type = response.headers.get('content-type') ?? '';
  return (type.includes('json') ? await response.json() : await response.text()) as T;
}

export const get = <T = unknown>(path: string, base = API) => request<T>('GET', path, undefined, base);
export const post = <T = unknown>(path: string, body: unknown = {}, base = API) => request<T>('POST', path, body, base);
export const put = <T = unknown>(path: string, body: unknown) => request<T>('PUT', path, body);
export const patch = <T = unknown>(path: string, body: unknown) => request<T>('PATCH', path, body);
export const del = <T = unknown>(path: string) => request<T>('DELETE', path);

export function query(params: Record<string, string | number | boolean | null | undefined | string[]>) {
  const q = new URLSearchParams();
  for (const [k, v] of Object.entries(params)) {
    if (v === null || v === undefined || v === '') continue;
    if (Array.isArray(v)) v.forEach(x => q.append(k, x)); else q.set(k, String(v));
  }
  const s = q.toString();
  return s ? `?${s}` : '';
}

/** Reconnecting JSON WebSocket (exponential backoff). Close code 4401: not authenticated, no retry. */
export class LiveSocket<T> {
  private socket: WebSocket | null = null;
  private attempts = 0;
  private timer: ReturnType<typeof setTimeout> | undefined;
  private stopped = false;
  constructor(private readonly url: string, private readonly onMessage: (data: T) => void,
              private readonly onState: (state: 'connecting' | 'online' | 'offline' | 'unauthorized') => void) {}
  start() { this.stopped = false; this.open(); }
  stop() { this.stopped = true; clearTimeout(this.timer); this.socket?.close(); this.socket = null; }
  private open() {
    this.onState('connecting');
    const socket = this.socket = new WebSocket(this.url);
    socket.onopen = () => { this.attempts = 0; this.onState('online'); };
    socket.onmessage = event => { try { this.onMessage(JSON.parse(event.data)); } catch { /* malformed message ignored */ } };
    socket.onclose = event => {
      if (this.socket !== socket) return;
      if (event.code === 4401) { this.onState('unauthorized'); return; }
      this.onState('offline');
      if (!this.stopped) this.timer = setTimeout(() => this.open(), Math.min(10000, 500 * 2 ** Math.min(this.attempts++, 5)));
    };
  }
}
