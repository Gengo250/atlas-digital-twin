// Camera catalogue and frame contract of the perception service (Phase 15), shared by the operations console
// and the 3D twin's onboard-camera view. Pure functions only (unit-tested in test/cameras.test.ts).
//
// Connection and inference are independent: a camera can be ONLINE with inference DISABLED (raw video), or
// running inference on a frame that is now STALE. Everything shown to the operator is derived here from the
// backend's own fields, never guessed: the button label follows the backend's inference setting, the FPS is only
// shown while frames are current, boxes are only drawn on the frame they were predicted for and are marked
// inactive when that frame is stale.

export type ConnectionStatus = 'registered' | 'connecting' | 'online' | 'stale' | 'offline' | 'error' | 'unavailable' | 'disabled';
export type InferenceStateName = 'disabled' | 'starting' | 'running' | 'paused' | 'failed';

export interface Detection {
  class_id?: number; label: string; confidence: number; bbox_xyxy: [number, number, number, number];
  track_id?: string; track_state?: string; track_hits?: number;
  world?: { x: number; y: number; sigma_m: number; distance_m: number } | null; rejected?: string;
}
export interface FrameInference {
  state: InferenceStateName; reason: string | null; enabled: boolean; demand: number; target_fps: number; scheduled_fps: number;
  tier: string | null; running: boolean; ran: boolean; fps?: number; last_inference_at: number | null;
}
export interface FrameHeader {
  type: 'detections'; source_id: string; source_kind: string; robot_id: string | null; camera_id: string | null; label?: string;
  mode?: 'inference' | 'preview' | 'probe'; frame_id: number; stamp: number; clock: string; world_sequence: number | null;
  width: number; height: number; jpeg_width?: number; jpeg_height?: number; model: string; model_name: string; device: string;
  confidence_threshold: number; detections: Detection[]; fps: number; timing_ms: Record<string, number>; state_age_ms: number | null;
  calibration?: { version: string | null; valid: boolean; reason: string | null } | null; rejected?: Record<string, number>;
  coverage_zones?: number | null; occupancy_contribution?: boolean; inference?: FrameInference; published_wall?: number;
  connection_status?: ConnectionStatus; replayed?: boolean; replay_age_s?: number;
}
export interface SourceSettings {
  inference_enabled: boolean; inference_fps: number; occupancy: boolean; preview_quality: 'auto' | 'low' | 'medium' | 'high';
  preview_fps: number; image_size: number | null; confidence_threshold: number | null;
}
export interface CameraSource {
  id: string; kind: string; label: string; group: 'fixed' | 'onboard' | 'external'; location: string | null; robot_id: string | null;
  camera_id: string | null; active: boolean; registered: boolean; origin: string; status: ConnectionStatus; connection_status: ConnectionStatus;
  source_available: boolean; last_error: string | null; age_s: number | null; last_frame_at: number | null; capture_fps: number;
  stream: { viewers: number; mode: string; streaming: boolean; preview_quality: string; preview_fps: number };
  inference: Omit<FrameInference, 'ran'>; inference_enabled: boolean; inference_running: boolean; occupancy_active: boolean;
  calibration_status: 'valid' | 'invalid' | 'unknown'; calibration: { version: string | null; valid: boolean; reason: string | null } | null;
  last_detection_at: number | null; thumbnail_at: number | null; settings: SourceSettings; settings_origin: string;
  settings_version: number | null; settings_error: string | null; clients: number;
  processing: { fps: number; latency_ms_p50: number | null; latency_ms_p95: number | null; inference_ms_p50: number | null;
    inference_ms_p95?: number | null; frames: number; objects: number; dropped_stale: number; rejected: Record<string, number>; age_s: number | null };
  ros_topics?: { image: string; camera_info: string; detections: string };
}

export const GROUPS: { id: CameraSource['group']; title: string }[] = [
  { id: 'fixed', title: 'CÂMERAS INDUSTRIAIS' }, { id: 'onboard', title: 'CÂMERAS EMBARCADAS' }, { id: 'external', title: 'FONTES EXTERNAS' },
];
export const CONNECTION_PT: Record<string, string> = {
  registered: 'Registrada', connecting: 'Conectando', online: 'Online', stale: 'Sem quadros recentes', offline: 'Desconectada',
  error: 'Erro', unavailable: 'Indisponível', disabled: 'Fonte desativada',
};
export const INFERENCE_PT: Record<InferenceStateName, string> = {
  disabled: 'Inferência desativada', starting: 'Iniciando inferência', running: 'Inferência em execução', paused: 'Inferência pausada',
  failed: 'Inferência com falha',
};
/** Chip class of the operations console for a state. */
export const CHIP: Record<string, string> = {
  registered: 'queued', connecting: 'pending', online: 'online', stale: 'stale', offline: 'offline', error: 'error', unavailable: 'stale',
  disabled: 'disabled', starting: 'pending', running: 'running', paused: 'stale', failed: 'failed',
};

export const STALE_MIN_S = 2.5;

/** Parse one perception message (uint32 LE header length, JSON header, JPEG); throws on a malformed frame. */
export function parseFrame(data: ArrayBuffer): { header: FrameHeader; jpeg: Blob } {
  if (data.byteLength < 4) throw new Error('quadro vazio');
  const length = new DataView(data).getUint32(0, true);
  if (4 + length > data.byteLength) throw new Error('cabeçalho truncado');
  const header = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, length))) as FrameHeader;
  if (header.type !== 'detections' || typeof header.source_id !== 'string' || !Number.isFinite(header.frame_id)
      || !(header.width > 0 && header.height > 0) || !Array.isArray(header.detections)) throw new Error('quadro inválido');
  for (const d of header.detections)
    if (!Array.isArray(d.bbox_xyxy) || d.bbox_xyxy.length !== 4 || !d.bbox_xyxy.every(Number.isFinite)) throw new Error('detecção inválida');
  return { header, jpeg: new Blob([new Uint8Array(data, 4 + length)], { type: 'image/jpeg' }) };
}

/** Did this frame go through the model? Older services (Phase 7–14) only sent processed frames. */
export const inferenceRan = (h: FrameHeader) => h.inference ? h.inference.ran : true;

/** Seconds since the frame was published by the service, given when it was received (performance.now()/1000). */
export function frameAge(h: FrameHeader, receivedAt: number, now: number) {
  return Math.max(0, now - receivedAt) + (h.replayed ? h.replay_age_s ?? 0 : 0);
}

/** A frame is stale when it is older than three periods of the rate the source runs at (at least STALE_MIN_S). */
export function isStale(h: FrameHeader, age: number) {
  const fps = inferenceRan(h) ? (h.inference?.scheduled_fps || h.fps || 0) : (h.fps || 0);
  return age > Math.max(STALE_MIN_S, fps > 0 ? 3 / fps : STALE_MIN_S);
}

/** Box overlay of a frame: drawn only for a processed frame; 'inactive' (dimmed, dashed) when the frame is stale
 * or inference has been switched off since; never drawn on a raw frame. */
export function overlayState(h: FrameHeader, stale: boolean, inferenceNow: InferenceStateName | null): 'active' | 'inactive' | 'none' {
  if (!inferenceRan(h) || !h.detections.length) return 'none';
  if (stale || (inferenceNow !== null && inferenceNow !== 'running')) return 'inactive';
  return 'active';
}

/** Persistent inference control of a camera (ADMIN): label and whether it is applying a change. */
export function inferenceButton(source: Pick<CameraSource, 'inference_enabled' | 'inference'>, pending: boolean | null) {
  if (pending !== null) return { label: pending ? 'Ativando inferência…' : 'Desativando inferência…', busy: true, enable: pending };
  return source.inference_enabled ? { label: 'Desativar inferência', busy: false, enable: false }
    : { label: 'Ativar inferência', busy: false, enable: true };
}

/** Is a pending change visible in the backend's state? */
export function settled(source: Pick<CameraSource, 'inference_enabled'>, wanted: boolean) { return source.inference_enabled === wanted; }

/** Human freshness of a wall-clock instant (seconds since the epoch) relative to ``nowWall``. */
export function freshness(at: number | null | undefined, nowWall: number) {
  if (!at) return 'sem quadros ainda';
  const s = Math.max(0, nowWall - at);
  if (s < 1.5) return 'agora';
  if (s < 90) return `há ${Math.round(s)} s`;
  if (s < 5400) return `há ${Math.round(s / 60)} min`;
  return `há ${Math.round(s / 3600)} h`;
}

/** FPS to show for a source: only while its frames are current (an old measurement is not current). */
export function currentFps(source: CameraSource) {
  const fps = source.inference_running ? source.processing.fps : source.capture_fps;
  return source.connection_status === 'online' && fps > 0 ? fps : null;
}

export type Layout = '1' | '2' | '4' | '9' | 'custom';
export const LAYOUTS: { id: Layout; label: string; slots: number }[] = [
  { id: '1', label: 'Uma câmera', slots: 1 }, { id: '2', label: '2 câmeras', slots: 2 }, { id: '4', label: 'Grade 2 × 2', slots: 4 },
  { id: '9', label: 'Grade 3 × 3', slots: 9 }, { id: 'custom', label: 'Seleção livre', slots: 12 },
];
/** Stream quality and rate requested per tile: full quality only for a single camera; thumbnails stay small. */
export function tileStream(layout: Layout, tiles: number) {
  const n = layout === 'custom' ? tiles : Number(layout);
  if (n <= 1) return { quality: 'high' as const, fps: null };
  if (n <= 2) return { quality: 'medium' as const, fps: null };
  if (n <= 4) return { quality: 'medium' as const, fps: 3 };
  return { quality: 'low' as const, fps: 2 };
}
export function gridColumns(layout: Layout, tiles: number) {
  const n = layout === 'custom' ? tiles : Number(layout);
  return n <= 1 ? 1 : n <= 2 ? 2 : n <= 4 ? 2 : 3;
}

/** Image → viewport transform: the frame letterboxed into the viewport with its own aspect ratio. */
export function letterbox(vw: number, vh: number, width: number, height: number) {
  const scale = Math.min(vw / width, vh / height);
  return { scale, x: (vw - width * scale) / 2, y: (vh - height * scale) / 2 };
}
