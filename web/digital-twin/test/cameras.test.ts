import { describe, expect, it } from 'vitest';
import {
  currentFps, frameAge, freshness, gridColumns, inferenceButton, isStale, letterbox, overlayState, parseFrame, settled, tileStream,
  type CameraSource, type FrameHeader,
} from '../src/ops/cameraState';
import { coverageRuns } from '../src/atlas/coverage/CoverageOverlay';

function header(over: Partial<FrameHeader> = {}): FrameHeader {
  return {
    type: 'detections', source_id: 'fixed:cam_06', source_kind: 'sim_fixed', robot_id: null, camera_id: 'cam_06', frame_id: 7, stamp: 1,
    clock: 'sim', world_sequence: 1, width: 1280, height: 720, model: 'b2', model_name: 'yolo26n', device: 'cuda:0', confidence_threshold: .35,
    detections: [{ label: 'person', confidence: .9, bbox_xyxy: [1, 2, 30, 40] }], fps: 5, timing_ms: {}, state_age_ms: null,
    inference: { state: 'running', reason: null, enabled: true, demand: 0, target_fps: 5, scheduled_fps: 5, tier: 'operational', running: true, ran: true, last_inference_at: 1 },
    ...over,
  };
}
function encode(h: object, jpeg = new Uint8Array([0xff, 0xd8, 0xff])) {
  const json = new TextEncoder().encode(JSON.stringify(h));
  const out = new Uint8Array(4 + json.length + jpeg.length);
  new DataView(out.buffer).setUint32(0, json.length, true);
  out.set(json, 4); out.set(jpeg, 4 + json.length);
  return out.buffer;
}
function source(over: Partial<CameraSource> = {}): CameraSource {
  return {
    id: 'fixed:cam_06', kind: 'sim_fixed', label: 'CAM-06', group: 'fixed', location: 'doca', robot_id: null, camera_id: 'cam_06', active: true,
    registered: true, origin: 'config', status: 'online', connection_status: 'online', source_available: true, last_error: null, age_s: .2,
    last_frame_at: 1, capture_fps: 4.8, stream: { viewers: 1, mode: 'inference', streaming: true, preview_quality: 'auto', preview_fps: 4 },
    inference: { state: 'running', reason: null, enabled: true, demand: 0, target_fps: 5, scheduled_fps: 5, tier: 'operational', running: true, last_inference_at: 1 },
    inference_enabled: true, inference_running: true, occupancy_active: true, calibration_status: 'valid', calibration: null, last_detection_at: 1,
    thumbnail_at: 1, settings: { inference_enabled: true, inference_fps: 5, occupancy: true, preview_quality: 'auto', preview_fps: 4, image_size: null, confidence_threshold: null },
    settings_origin: 'profile', settings_version: null, settings_error: null, clients: 1,
    processing: { fps: 4.9, latency_ms_p50: 80, latency_ms_p95: 120, inference_ms_p50: 12, frames: 100, objects: 3, dropped_stale: 0, rejected: {}, age_s: .2 },
    ...over,
  };
}

describe('perception frame contract', () => {
  it('parses a frame and refuses malformed ones', () => {
    const { header: h, jpeg } = parseFrame(encode(header()));
    expect(h.source_id).toBe('fixed:cam_06');
    expect(jpeg.size).toBe(3);
    expect(() => parseFrame(new ArrayBuffer(2))).toThrow();
    expect(() => parseFrame(encode({ ...header(), width: 0 }))).toThrow('quadro inválido');
    expect(() => parseFrame(encode({ ...header(), detections: [{ label: 'x', confidence: 1, bbox_xyxy: [1, 2, 3] }] }))).toThrow('detecção inválida');
    const truncated = new Uint8Array(encode(header())).slice(0, 20).buffer;
    expect(() => parseFrame(truncated)).toThrow('truncado');
  });

  it('never draws boxes on a raw frame and dims them on a stale one (Bug 03)', () => {
    const raw = header({ inference: { ...header().inference!, ran: false, state: 'disabled', running: false } });
    expect(overlayState(raw, false, 'disabled')).toBe('none');
    expect(overlayState(header(), false, 'running')).toBe('active');
    expect(overlayState(header(), true, 'running')).toBe('inactive');
    expect(overlayState(header(), false, 'disabled')).toBe('inactive');      // inference switched off since
    expect(overlayState(header({ detections: [] }), false, 'running')).toBe('none');
    expect(overlayState(header({ inference: undefined }), false, null)).toBe('active');   // Phase 7–14 services
  });

  it('marks frames stale after three periods (at least 2.5 s) and counts replay age', () => {
    expect(isStale(header(), 0.5)).toBe(false);
    expect(isStale(header(), 2.6)).toBe(true);
    const slow = header({ inference: { ...header().inference!, scheduled_fps: .5 } });
    expect(isStale(slow, 5)).toBe(false);
    expect(isStale(slow, 6.5)).toBe(true);
    expect(frameAge(header({ replayed: true, replay_age_s: 4 }), 10, 10.5)).toBeCloseTo(4.5);
  });
});

describe('catalogue presentation', () => {
  it('labels the inference button from the backend state, never from a stale guess', () => {
    expect(inferenceButton({ inference_enabled: true, inference: source().inference }, null)).toEqual({ label: 'Desativar inferência', busy: false, enable: false });
    expect(inferenceButton({ inference_enabled: false, inference: source().inference }, null).label).toBe('Ativar inferência');
    expect(inferenceButton({ inference_enabled: true, inference: source().inference }, false)).toMatchObject({ busy: true, label: 'Desativando inferência…' });
    expect(settled({ inference_enabled: false }, false)).toBe(true);
    expect(settled({ inference_enabled: true }, false)).toBe(false);
  });

  it('shows FPS only while frames are current', () => {
    expect(currentFps(source())).toBe(4.9);
    expect(currentFps(source({ connection_status: 'stale' }))).toBeNull();
    expect(currentFps(source({ inference_running: false, capture_fps: 0 }))).toBeNull();
    expect(currentFps(source({ inference_running: false, capture_fps: .1 }))).toBe(.1);
  });

  it('formats freshness', () => {
    expect(freshness(null, 10)).toBe('sem quadros ainda');
    expect(freshness(9.5, 10)).toBe('agora');
    expect(freshness(0, 40)).toBe('sem quadros ainda');
    expect(freshness(10, 40)).toBe('há 30 s');
    expect(freshness(10, 610)).toBe('há 10 min');
  });

  it('adapts stream quality and columns to the layout', () => {
    expect(tileStream('1', 1)).toEqual({ quality: 'high', fps: null });
    expect(tileStream('4', 4)).toEqual({ quality: 'medium', fps: 3 });
    expect(tileStream('9', 9)).toEqual({ quality: 'low', fps: 2 });
    expect(tileStream('custom', 2).quality).toBe('medium');
    expect([gridColumns('1', 1), gridColumns('2', 2), gridColumns('4', 4), gridColumns('9', 9), gridColumns('custom', 7)]).toEqual([1, 2, 2, 3, 3]);
  });

  it('letterboxes frames of any aspect ratio', () => {
    expect(letterbox(800, 600, 1280, 720)).toEqual({ scale: .625, x: 0, y: 75 });
    expect(letterbox(400, 400, 640, 480)).toEqual({ scale: .625, x: 0, y: 50 });
  });
});

describe('coverage overlay runs', () => {
  it('merges equal classes of a row and skips cells off the floor', () => {
    const grid = { x0: 0, y0: 0, nx: 5, ny: 2, resolution: 1 };
    const floor = Uint8Array.from([1, 1, 1, 0, 1, 1, 1, 1, 1, 1]);
    const geom = Uint8Array.from([0, 1, 1, 1, 1, 1, 1, 1, 0, 0]);
    const eff = Uint8Array.from([0, 0, 1, 1, 2, 1, 1, 2, 0, 0]);
    const runs = coverageRuns(grid, floor, geom, eff);
    expect(runs.map(r => `${r.cls}:${r.x}:${r.length}`)).toEqual([
      'none:0:1', 'geometric:1:1', 'effective:2:1', 'overlap:4:1',
      'effective:0:2', 'overlap:2:1', 'none:3:2',
    ]);
    expect(runs.every(r => r.y === .5 || r.y === 1.5)).toBe(true);
  });
});
