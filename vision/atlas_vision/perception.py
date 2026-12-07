"""Live perception: video sources → one shared YOLO26n model → tracks → world observations → Gateway.

Sources (atlas_vision/sources.py): the AMRs' onboard cameras and the campus's fixed industrial cameras rendered
by the camera worker from the live world state, and physical sources (file, USB, RTSP/HTTP) read with OpenCV.
Pipeline per source (one asyncio task each, one frame in flight per source):
  1. capture: newest frame of the source (rendered frames carry the engine time they show and the exact camera
     pose of that frame; physical frames carry their wall-clock capture time); stale frames are refused;
  2. inference: the shared model (one instance, one inference at a time, in a worker thread); a frame that waited
     longer than ``max_frame_age_s`` for the model is dropped instead of queued;
  3. tracking: ByteTrack per source and session (atlas_vision/tracking.py): ids ``<source>:<session>:<n>``;
  4. projection: with a valid calibration, each tracked detection's ground contact → world (x, y) with an
     uncertainty, or a rejection reason (atlas_vision/projection.py); no calibration → no spatial output;
  5. coverage: the zones the camera currently sees (atlas_vision/coverage.py), the evidence of absence;
  6. delivery: browser clients of that source get the processed frame (JPEG) with its detections, track ids and
     world estimates in one message; the Gateway gets the observation batch (POST, service token, at most one
     request in flight per source: a slow Gateway drops batches, counted, never queues them); ROS topics when
     rclpy is available.
The rate per source is capped (``fps``) and falls by itself when capture or inference take longer. The lite
engine, Nav2 and the Gateway never wait on any of this.
"""
import asyncio
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
import os
import struct
import time
import urllib.error
import urllib.request
import cv2
import numpy as np
from fastapi import WebSocket, WebSocketDisconnect
from .classes import names as class_names
from .models import model_identity, resolve_checkpoint, resolve_device
from .render_worker import RenderChannel
from .sources import RENDERED, OpenCVSource, RenderedSource, SourceSpec

COLOURS = [(80, 80, 255), (0, 200, 255), (120, 255, 60), (255, 170, 60), (255, 80, 200), (0, 130, 255)]


def robot_namespace(robot_id, root='amr_01'):
    """Same convention as amr_lite_sim/fleet.py (reference robot on the root topics)."""
    return '' if robot_id == root else robot_id


class Detector:
    """The one model instance shared by every source."""

    def __init__(self, path, device='auto', image_size=640, confidence=.35, iou=.7, threads=None):
        import torch
        self.device = resolve_device(device)
        if self.device == 'cpu' and threads:
            torch.set_num_threads(int(threads))
        self.image_size, self.confidence, self.iou = image_size, confidence, iou
        self.previous = None
        self.load(path)

    def load(self, path, expected_sha256=None):
        from ultralytics import YOLO
        checkpoint = resolve_checkpoint(path)
        if expected_sha256 and hashlib.sha256(checkpoint.read_bytes()).hexdigest() != expected_sha256:
            raise ValueError('checkpoint checksum differs from the registered model')
        model = YOLO(str(checkpoint))
        names = [model.names[i] for i in sorted(model.names)]
        if names != class_names():
            raise ValueError(f'checkpoint classes {names} differ from configs/dataset.yaml {class_names()}')
        model.predict(np.zeros((480, 640, 3), np.uint8), imgsz=self.image_size, device=self.device, verbose=False)
        if getattr(self, 'model', None) is not None:
            self.previous = (self.model, self.names, self.identity)
        self.model, self.names, self.identity = model, names, model_identity(checkpoint)

    def rollback(self):
        if self.previous is None:
            raise ValueError('no previous model loaded in this session')
        current = (self.model, self.names, self.identity)
        self.model, self.names, self.identity = self.previous
        self.previous = current

    def predict(self, rgb, image_size=None):
        """Detections in the frame's own pixel coordinates (xyxy), and the timing in ms."""
        started = time.perf_counter()
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)   # Ultralytics treats numpy arrays as BGR
        result = self.model.predict(bgr, imgsz=image_size or self.image_size, conf=min(self.confidence, .1), iou=self.iou,
                                    device=self.device, verbose=False)[0]
        detections = [{'class_id': int(c), 'label': self.names[int(c)], 'confidence': round(float(s), 4),
                       'bbox_xyxy': [round(float(v), 1) for v in b]}
                      for c, s, b in zip(result.boxes.cls, result.boxes.conf, result.boxes.xyxy)]
        speed = {k: round(v, 2) for k, v in result.speed.items()}
        speed['total'] = round((time.perf_counter()-started)*1000, 2)
        return detections, speed


class RosOutput:
    """Optional ROS publication (Image, CameraInfo, Detection2DArray) per source."""

    def __init__(self, specs):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        from vision_msgs.msg import Detection2DArray
        if not rclpy.ok():
            rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('atlas_perception')
        self.publishers = {}
        for s in specs:
            base = self.base(s)
            self.publishers[s.id] = (self.node.create_publisher(Image, base+'camera/image_raw', qos_profile_sensor_data),
                                     self.node.create_publisher(CameraInfo, base+'camera/camera_info', qos_profile_sensor_data),
                                     self.node.create_publisher(Detection2DArray, base+'perception/detections', 10))

    @staticmethod
    def base(spec):
        if spec.kind == 'sim_onboard':
            ns = robot_namespace(spec.robot_id)
            return f'/{ns}/' if ns else '/'
        return f'/cameras/{(spec.camera_id or spec.id).replace(":", "_")}/'

    def publish(self, spec, frame, detections):
        from builtin_interfaces.msg import Time
        from sensor_msgs.msg import CameraInfo, Image
        from vision_msgs.msg import BoundingBox2D, Detection2D, Detection2DArray, ObjectHypothesisWithPose
        image_pub, info_pub, det_pub = self.publishers[spec.id]
        sec, nsec = divmod(int(round(frame.stamp*1e9)), 1_000_000_000)
        stamp = Time(sec=sec, nanosec=nsec)
        if spec.kind == 'sim_onboard':
            ns = robot_namespace(spec.robot_id)
            frame_id = (f'{ns}/' if ns else '')+'camera_optical_frame'
        else:
            frame_id = f'{(spec.camera_id or spec.id).replace(":", "_")}_optical_frame'
        h, w = frame.rgb.shape[:2]
        image = Image(height=h, width=w, encoding='rgb8', is_bigendian=0, step=w*3, data=frame.rgb.tobytes())
        image.header.stamp, image.header.frame_id = stamp, frame_id
        intr = (frame.header.get('camera') or {}).get('intrinsics')
        if intr:
            fx, fy, cx, cy = intr['fx'], intr['fy'], intr['cx'], intr['cy']
        else:
            fx = fy = (w/2)/math.tan(frame.header.get('camera', {}).get('horizontal_fov_rad', 1.2)/2)
            cx, cy = w/2, h/2
        info = CameraInfo(height=h, width=w, distortion_model='plumb_bob', d=[0.]*5,
                          k=[fx, 0., cx, 0., fy, cy, 0., 0., 1.], r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                          p=[fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.])
        info.header = image.header
        array = Detection2DArray()
        array.header = image.header
        for d in detections:
            x0, y0, x1, y1 = d['bbox_xyxy']
            det = Detection2D()
            det.header = image.header
            det.bbox = BoundingBox2D()
            det.bbox.center.position.x, det.bbox.center.position.y = (x0+x1)/2, (y0+y1)/2
            det.bbox.size_x, det.bbox.size_y = x1-x0, y1-y0
            det.id = d.get('track_id') or ''
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = d['label'], d['confidence']
            det.results.append(hyp)
            array.detections.append(det)
        image_pub.publish(image)
        info_pub.publish(info)
        det_pub.publish(array)

    def close(self):
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


def next_frame_start(deadline, started, period, now):
    """Start time of a source's next frame on a fixed cadence: one period after the previous slot (or after this
    frame's start when there is none). A slot that is already more than one period late is dropped (the cadence
    restarts now), so overruns are made up by shorter waits but never by a burst of frames."""
    nxt = (started if deadline is None else deadline)+period
    return now if now-nxt > period else nxt


class SourceStats:
    def __init__(self):
        self.frames = self.dropped_stale = self.capture_errors = 0
        self.last_error = None
        self.last_published = None
        self.times = deque(maxlen=60)           # publication wall times (rate)
        self.latency = deque(maxlen=120)        # capture request → published (ms)
        self.state_age = deque(maxlen=120)      # Gateway world-state send time → published (ms)
        self.inference = deque(maxlen=120)
        self.objects = 0
        self.rejected = Counter()
        self.gateway = Counter()                # sent | dropped_busy | failed
        self.gateway_ms = deque(maxlen=120)     # observation batch POST duration (off the frame loop, P13.5)
        self.frames_refused = Counter()         # tracker: out_of_order | repeated frame stamps
        self.tracker_resets = 0                 # new simulation session (stamps restart): tracks not carried over

    def snapshot(self):
        rate = (len(self.times)-1)/(self.times[-1]-self.times[0]) if len(self.times) > 1 and self.times[-1] > self.times[0] else 0.
        pct = lambda values, q: round(float(np.percentile(values, q)), 1) if values else None
        return {'frames': self.frames, 'dropped_stale': self.dropped_stale, 'capture_errors': self.capture_errors,
                'last_error': self.last_error, 'fps': round(rate, 2), 'latency_ms_p50': pct(self.latency, 50),
                'latency_ms_p95': pct(self.latency, 95), 'state_to_detection_ms_p50': pct(self.state_age, 50),
                'state_to_detection_ms_p95': pct(self.state_age, 95), 'inference_ms_p50': pct(self.inference, 50),
                'inference_ms_p95': pct(self.inference, 95), 'objects': self.objects, 'rejected': dict(self.rejected),
                'gateway': dict(self.gateway), 'gateway_post_ms_p50': pct(self.gateway_ms, 50),
                'gateway_post_ms_p95': pct(self.gateway_ms, 95), 'frames_refused': dict(self.frames_refused), 'tracker_resets': self.tracker_resets,
                'age_s': round(time.monotonic()-self.last_published, 2) if self.last_published else None}


class GatewayClient:
    """Observation batches and source status to the Gateway (service token); one request in flight per key."""

    def __init__(self, base, token, executor):
        self.base, self.token, self.executor = base.rstrip('/'), token, executor
        self.busy = set()
        self.last_error = None

    def _post(self, path, body):
        data = json.dumps(body, default=float).encode()
        headers = {'Content-Type': 'application/json'}
        if self.token:
            headers['Authorization'] = f'Bearer {self.token}'
        req = urllib.request.Request(self.base+path, data=data, method='POST', headers=headers)
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.status

    async def post(self, key, path, body):
        """'sent' | 'dropped_busy' | 'failed' (never waits for an earlier request of the same key)."""
        if key in self.busy:
            return 'dropped_busy'
        self.busy.add(key)
        try:
            await asyncio.get_running_loop().run_in_executor(self.executor, self._post, path, body)
            self.last_error = None
            return 'sent'
        except (urllib.error.URLError, OSError, ValueError) as error:
            self.last_error = str(error)[:200]
            return 'failed'
        finally:
            self.busy.discard(key)


class Perception:
    def __init__(self, config, specs, gateway_token=None):
        from .projection import ProjectionConfig
        self.config, self.specs = config, {s.id: s for s in specs}
        self.channel = RenderChannel()
        self.detector = Detector(config['model_path'], config['device'], config['image_size'], config['confidence_threshold'],
                                 config['iou_threshold'], config.get('torch_threads'))
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='yolo')
        self.encoder = ThreadPoolExecutor(max_workers=2, thread_name_prefix='jpeg')
        self.io = ThreadPoolExecutor(max_workers=4, thread_name_prefix='gateway')
        self.model_lock = asyncio.Lock()
        self.enabled = bool(config.get('enabled', True))
        self.session = time.strftime('%H%M%S', time.gmtime())
        self.clients = {s: set() for s in self.specs}
        self.latest = {}
        self.latest_frame = {}                 # source → (rgb, detections, header) for evidence frames
        self.stats = {s: SourceStats() for s in self.specs}
        self.counters = {s: 0 for s in self.specs}
        self.sources = {}
        self.trackers = {}
        self.tracker_engine = {}                # source id → engine session its tracker was fed from
        self.calibration_info = {}
        self.projection = {'sim_fixed': ProjectionConfig(max_range_m=float(config.get('fixed_max_range_m', 35.)), max_sigma_m=1.2),
                           'sim_onboard': ProjectionConfig(max_range_m=float(config.get('onboard_max_range_m', 15.)), max_sigma_m=1.0),
                           'physical': ProjectionConfig(max_range_m=float(config.get('fixed_max_range_m', 35.)), max_sigma_m=1.2)}
        self.gateway = GatewayClient(config['gateway'], gateway_token, self.io) if config.get('report_to_gateway', True) else None
        self.coverage = None
        self.coverage_error = None
        try:
            from .coverage import CoverageModel
            self.coverage = CoverageModel()
        except Exception as error:            # no coverage → the Gateway never treats absence as evidence
            self.coverage_error = f'{error.__class__.__name__}: {error}'[:200]
        from .calibration import CalibrationStore
        from .paths import VISION
        self.calibrations = CalibrationStore(VISION/'calibrations')
        self.ros = None
        if config.get('ros', {}).get('enabled'):
            try:
                self.ros = RosOutput(list(self.specs.values()))
            except (ImportError, RuntimeError) as error:   # ROS not sourced: the WebSocket output still works
                self.ros_error = str(error)
        self.tasks = []
        self.posts = set()                       # observation POSTs in flight (deliver)
        self.inference_error = None

    # ---------------------------------------------------------------- lifecycle
    def start(self):
        for spec in self.specs.values():
            self._open(spec)
        self.tasks = [asyncio.create_task(self.source_loop(s), name=f'perception-{s}') for s in self.specs]
        if self.gateway is not None:
            self.tasks.append(asyncio.create_task(self.report_loop(), name='perception-status'))

    def _open(self, spec):
        w, h = self.capture_size(spec)
        if spec.kind in RENDERED:
            self.sources[spec.id] = RenderedSource(spec, self.channel, w, h, self.config['max_frame_age_s'])
        else:
            src = OpenCVSource(spec, max_age_s=max(1., self.config['max_frame_age_s']))
            src.start()
            self.sources[spec.id] = src

    def capture_size(self, spec):
        if spec.width and spec.height:
            return spec.width, spec.height
        if spec.kind == 'sim_fixed':
            c = self.config.get('fixed_capture', {'width': 1280, 'height': 720})
            return c['width'], c['height']
        return self.config['capture']['width'], self.config['capture']['height']

    async def stop(self):
        pending = [*self.tasks, *self.posts]
        for task in pending:
            task.cancel()
        await asyncio.gather(*pending, return_exceptions=True)
        for src in self.sources.values():
            src.close()
        for pool in (self.executor, self.encoder, self.io):
            pool.shutdown(wait=False)
        if self.ros:
            self.ros.close()

    def tracker_for(self, source_id, spec, engine, stats):
        """The source's tracker for a frame of simulation session ``engine`` (None for physical sources).

        A new simulation session restarts the simulation clock: frame stamps go back to zero. The tracker refuses
        stamps older than its last one, so without a reset every frame of the new session would be dropped as out of
        order (F9.6: perception silent after a runtime restart while the sources looked online). Track ids embed the
        session; after a reset they get a suffix so they never collide with the old ones."""
        tracker = self.trackers.get(source_id)
        if tracker is not None and engine is not None and self.tracker_engine.get(source_id) not in (None, engine):
            tracker.disconnected()
            tracker = None
            stats.tracker_resets += 1
        if tracker is None:
            from .tracking import SourceTracker
            session = self.session if not stats.tracker_resets else f'{self.session}.{stats.tracker_resets}'
            tracker = self.trackers[source_id] = SourceTracker(source_id, session, self.detector.names, fps=spec.fps)
        if engine is not None:
            self.tracker_engine[source_id] = engine
        return tracker

    def set_enabled(self, source_id, enabled):
        spec = self.specs[source_id]
        spec.enabled = enabled
        if not enabled:
            tracker = self.trackers.get(source_id)
            if tracker is not None:
                tracker.disconnected()
            self.sources[source_id].status.state = 'disabled'

    # ---------------------------------------------------------------- calibration
    def camera_model(self, spec, frame):
        """(CameraModel or None, calibration version, valid, reason) for this frame."""
        from .calibration import from_frame_header
        if spec.kind in RENDERED:
            cam = frame.header.get('camera')
            if not cam or 'intrinsics' not in cam:
                return None, None, False, 'renderer header without camera model'
            model = from_frame_header(cam)
            if spec.kind == 'sim_fixed':
                stored = self.calibrations.load(spec.camera_id)
                body = json.dumps({'i': cam['intrinsics'], 'p': cam['position_world'], 'a': cam['optical_axes_world']}, sort_keys=True)
                version = stored.version if stored is not None else hashlib.sha256(body.encode()).hexdigest()[:16]
                if stored is not None:
                    from .calibration import model_difference_px
                    ref = stored.model()
                    w, h = ref.intrinsics.width, ref.intrinsics.height
                    grid = np.array([(u, v) for u in np.linspace(.1*w, .9*w, 5) for v in np.linspace(.4*h, .95*h, 4)])
                    pts, ok = ref.ground_points(grid)
                    floor = np.column_stack([pts[ok][:, :2], np.zeros(int(ok.sum()))]) if ok.any() else np.zeros((0, 3))
                    diff = model_difference_px(ref, model, floor) if len(floor) else 0.
                    if diff > 2.:
                        return None, version, False, f'renderer camera differs from calibration {version} by {diff:.1f} px'
                return model, version, True, None
            stored = self.calibrations.load(spec.robot_id)
            return model, stored.version if stored is not None else 'renderer-pose', True, None
        stored = self.calibrations.load(spec.id)
        if stored is None:
            return None, None, False, 'no calibration for this physical source'
        if not stored.valid:
            return None, stored.version, False, stored.validity_reason or 'calibration marked invalid'
        h, w = frame.rgb.shape[:2]
        if (stored.intrinsics['width'], stored.intrinsics['height']) != (w, h):
            return None, stored.version, False, f'calibration resolution {stored.intrinsics["width"]}x{stored.intrinsics["height"]} ≠ frame {w}x{h}'
        return stored.model(), stored.version, True, None

    # ---------------------------------------------------------------- the per-source loop
    async def source_loop(self, source_id):
        from .projection import project
        loop = asyncio.get_running_loop()
        spec = self.specs[source_id]
        stats = self.stats[source_id]
        deadline = None                          # start time of the next frame on the source's fixed cadence
        while True:
            started = time.monotonic()
            source = self.sources[source_id]
            if not self.enabled or not spec.enabled:
                await asyncio.sleep(.3)
                continue
            if spec.kind in RENDERED:
                frame = await source.read()
            else:
                frame = await loop.run_in_executor(self.io, source.read, 2.)
            if frame is None:
                stats.capture_errors += spec.kind in RENDERED
                stats.last_error = source.status.last_error
                tracker = self.trackers.get(source_id)
                if tracker is not None and source.status.state in ('offline', 'error'):
                    tracker.disconnected()
                await asyncio.sleep(.5 if spec.kind in RENDERED else .05)
                continue
            captured = time.monotonic()
            async with self.model_lock:
                if time.monotonic()-captured > self.config['max_frame_age_s']:
                    stats.dropped_stale += 1
                    continue
                try:
                    detections, speed = await loop.run_in_executor(self.executor, self.detector.predict, frame.rgb, spec.image_size)
                    self.inference_error = None
                except Exception as error:               # CUDA failure, corrupted model: reported, retried
                    self.inference_error = f'{error.__class__.__name__}: {error}'[:200]
                    stats.last_error = self.inference_error
                    await asyncio.sleep(1.)
                    continue
            t_inf = time.monotonic()
            # ------------------------------------------------ tracking (ByteTrack gets the low-score detections too)
            tracker = self.tracker_for(source_id, spec, frame.header.get('engine_session'), stats)
            if stats.times and len(stats.times) > 5:
                tracker.set_rate(max(.5, stats.snapshot()['fps']))
            result = tracker.update(detections, frame.stamp)
            if result is None:
                stats.frames_refused['out_of_order' if tracker.last_stamp is not None and frame.stamp < tracker.last_stamp else 'repeated'] += 1
            per_det = result[0] if result is not None else [None]*len(detections)
            visible = []
            for d, t in zip(detections, per_det):
                if d['confidence'] < self.detector.confidence and (t is None or t.state != 'confirmed'):
                    continue                              # below the operating point and not continuing a track
                d = dict(d)
                if t is not None:
                    d['track_id'], d['track_state'], d['track_hits'] = t.track_id, t.state, t.hits
                    d['label'] = t.class_name or d['label']   # class by track vote (stable across frames)
                visible.append(d)
            # ------------------------------------------------ projection and coverage
            model, cal_version, cal_valid, cal_reason = self.camera_model(spec, frame)
            self.calibration_info[source_id] = {'version': cal_version, 'valid': cal_valid, 'reason': cal_reason}
            kind = spec.kind if spec.kind in RENDERED else 'physical'
            observations = []
            rejected = Counter()
            projected = project(model if cal_valid else None, visible, self.projection[kind])
            for d, (obs, reason) in zip(visible, projected):
                if obs is None:
                    d['world'] = None
                    d['rejected'] = reason
                    rejected[reason] += 1
                    continue
                d['world'] = {'x': round(obs.x, 3), 'y': round(obs.y, 3), 'sigma_m': round(obs.sigma_m, 3), 'distance_m': round(obs.distance_m, 2)}
                if d.get('track_id') and d.get('track_state') in ('tentative', 'confirmed'):
                    track = next((t for t in (per_det or ()) if t is not None and t.track_id == d['track_id']), None)
                    if track is not None:
                        track.world.append((frame.stamp, obs.x, obs.y))
                    observations.append({'track_id': d['track_id'], 'class_name': d['label'], 'confidence': d['confidence'],
                                         'x': obs.x, 'y': obs.y, 'sigma_m': obs.sigma_m, 'distance_m': obs.distance_m,
                                         'hits': d.get('track_hits'), 'velocity': track.velocity(tracker.config) if track is not None else None})
            stats.rejected.update(rejected)
            coverage = {}
            if cal_valid and model is not None and self.coverage is not None:
                rng = self.projection[kind].max_range_m
                coverage = (self.coverage.fixed(source_id, cal_version, model, rng) if spec.kind != 'sim_onboard'
                            else await loop.run_in_executor(self.io, self.coverage.compute, model, rng))
            # ------------------------------------------------ delivery
            jpeg = await loop.run_in_executor(self.encoder, self.encode, frame.rgb)
            self.counters[source_id] += 1
            published_wall = time.time()
            header = {'type': 'detections', 'source_id': source_id, 'source_kind': spec.kind, 'robot_id': spec.robot_id,
                      'camera_id': spec.camera_id, 'frame_id': self.counters[source_id], 'stamp': frame.stamp, 'clock': frame.clock,
                      'world_sequence': frame.header.get('world_sequence'), 'engine_session': frame.header.get('engine_session'),
                      'width': frame.rgb.shape[1], 'height': frame.rgb.shape[0], 'model': self.detector.identity['id'],
                      'model_name': 'YOLO26n', 'confidence_threshold': self.detector.confidence, 'device': self.detector.device,
                      'detections': visible, 'calibration': self.calibration_info[source_id], 'rejected': dict(rejected),
                      'coverage_zones': len(coverage),
                      'timing_ms': {'render': round(frame.header.get('render_ms', 0.), 1), 'capture': round((captured-started)*1000, 1),
                                    **{f'model_{k}': v for k, v in speed.items()},
                                    'post_inference': round((time.monotonic()-t_inf)*1000, 1),
                                    'end_to_end': round((time.monotonic()-started)*1000, 1)},
                      'state_age_ms': round(published_wall*1000-frame.header['server_wall_time']*1000, 1)
                      if frame.header.get('server_wall_time') else None}
            stats.frames += 1
            stats.last_error = None
            stats.last_published = time.monotonic()
            stats.times.append(stats.last_published)
            stats.latency.append(header['timing_ms']['end_to_end'])
            stats.inference.append(speed['total'])
            if header['state_age_ms'] is not None:
                stats.state_age.append(header['state_age_ms'])
            stats.objects = len(visible)
            header['fps'] = stats.snapshot()['fps']
            message = self.pack(header, jpeg)
            self.latest[source_id] = message
            self.latest_frame[source_id] = (frame.rgb, visible, header)
            for client in list(self.clients[source_id]):
                if client.full():
                    client.get_nowait()        # a slow browser only ever gets the newest frame
                client.put_nowait(message)
            if self.gateway is not None:
                cam = frame.header.get('camera') or {}
                batch = {'source_id': source_id, 'source_type': spec.kind, 'session': self.session, 'engine_session': frame.header.get('engine_session'),
                         'frame_seq': self.counters[source_id],
                         'sim_time': frame.stamp if frame.clock == 'sim' else None, 'captured_wall': frame.captured_wall,
                         'fps': header['fps'], 'calibration_valid': bool(cal_valid), 'calibration_version': cal_version,
                         'model_version': self.detector.identity['id'], 'coverage': coverage, 'observations': observations,
                         'camera_position': cam.get('position_world'), 'rejected': dict(rejected)}
                # Off the frame loop (P13.5): awaiting the POST here added its duration to every frame period of the
                # source. Order is kept by the client (one request in flight per source; a batch that finds the
                # previous one still in flight is counted as dropped_busy, as before).
                self.deliver(source_id, stats, batch)
            if self.ros:
                try:
                    self.ros.publish(spec, frame, visible)
                except Exception as error:     # ROS output must never stop perception
                    stats.last_error = f'ROS publish: {error}'[:200]
            # Fixed cadence (P13.5): the next frame starts one period after this one STARTED. A frame slower than the
            # period is made up by a shorter wait after it, never by a burst: at most one period of delay is carried.
            # (Sleeping `period - elapsed` lost every overrun: 4.25 FPS for a 5 FPS source with frames of ~170 ms.)
            deadline = next_frame_start(deadline, started, 1./max(.1, spec.fps), time.monotonic())
            await asyncio.sleep(max(0., deadline-time.monotonic()))

    def deliver(self, source_id, stats, batch):
        async def post():
            begun = time.monotonic()
            outcome = await self.gateway.post(source_id, '/api/v1/perception/observations', batch)
            stats.gateway[outcome] += 1
            if outcome == 'sent':
                stats.gateway_ms.append((time.monotonic()-begun)*1000)
        task = asyncio.create_task(post(), name=f'gateway-post-{source_id}')
        self.posts.add(task)
        task.add_done_callback(self.posts.discard)

    async def report_loop(self):
        while True:
            await asyncio.sleep(2.)
            report = {'sources': [{'id': sid, 'kind': s.kind, 'fps': self.stats[sid].snapshot()['fps'],
                                   'calibration': 'valid' if self.calibration_info.get(sid, {}).get('valid') else
                                   ('invalid' if sid in self.calibration_info else 'unknown'),
                                   **{k: v for k, v in self.sources[sid].status.snapshot().items() if k in ('status', 'last_error')}}
                                  for sid, s in self.specs.items()],
                      'inference': {'available': self.inference_error is None, 'reason': self.inference_error,
                                    'model': self.detector.identity['id'], 'device': self.detector.device}}
            await self.gateway.post('__status__', '/api/v1/perception/status', report)

    # ---------------------------------------------------------------- outputs
    def encode(self, rgb):
        ok, data = cv2.imencode('.jpg', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, self.config['jpeg_quality']])
        return data.tobytes()

    def annotated(self, source_id):
        """JPEG of the newest processed frame with its boxes, classes, track ids and world estimates drawn."""
        item = self.latest_frame.get(source_id)
        if item is None:
            return None, None
        rgb, detections, header = item
        img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for d in detections:
            x0, y0, x1, y1 = map(int, d['bbox_xyxy'])
            colour = COLOURS[d['class_id'] % len(COLOURS)]
            cv2.rectangle(img, (x0, y0), (x1, y1), colour, 2)
            text = f"{d['label']} {d['confidence']:.2f}"
            if d.get('track_id'):
                text += f" #{d['track_id'].rsplit(':', 1)[-1]}"
            if d.get('world'):
                text += f" ({d['world']['x']:.1f},{d['world']['y']:.1f})"
            cv2.putText(img, text, (x0, max(12, y0-4)), cv2.FONT_HERSHEY_SIMPLEX, .45, colour, 1, cv2.LINE_AA)
        stamp = f"{source_id}  frame {header['frame_id']}  t={header['stamp']:.2f} ({header['clock']})  model {header['model']}"
        cv2.putText(img, stamp, (8, img.shape[0]-10), cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 255), 1, cv2.LINE_AA)
        ok, data = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 88])
        return data.tobytes(), header['frame_id']

    @staticmethod
    def pack(header, jpeg):
        head = json.dumps(header, default=float).encode()
        return struct.pack('<I', len(head))+head+jpeg

    async def serve_client(self, socket: WebSocket, source_id):
        if source_id not in self.clients:
            await socket.close(code=1008, reason=f'unknown source {source_id}')
            return
        queue = asyncio.Queue(maxsize=1)
        await socket.accept()
        self.clients[source_id].add(queue)
        if source_id in self.latest:
            queue.put_nowait(self.latest[source_id])
        try:
            async def send():
                while True:
                    await asyncio.wait_for(socket.send_bytes(await queue.get()), 5.)

            async def receive():
                while (await socket.receive())['type'] != 'websocket.disconnect':
                    pass
            done, pending = await asyncio.wait([asyncio.create_task(send()), asyncio.create_task(receive())],
                                               return_when=asyncio.FIRST_COMPLETED)
            for task in pending:
                task.cancel()
        except (WebSocketDisconnect, asyncio.TimeoutError, OSError):
            pass
        finally:
            self.clients[source_id].discard(queue)

    def sources_status(self):
        return [{**s.public(), **self.sources[sid].status.snapshot(), 'processing': self.stats[sid].snapshot(),
                 'calibration': self.calibration_info.get(sid), 'clients': len(self.clients[sid])} for sid, s in self.specs.items()]

    def status(self):
        robots = {s.robot_id: self.stats[sid].snapshot() for sid, s in self.specs.items() if s.kind == 'sim_onboard'}
        return {'enabled': self.enabled, 'model': self.detector.identity, 'model_name': 'YOLO26n', 'device': self.detector.device,
                'confidence_threshold': self.detector.confidence,
                'max_inference_fps_per_robot': max((s.fps for s in self.specs.values() if s.kind == 'sim_onboard'), default=None),
                'image_size': self.detector.image_size, 'classes': self.detector.names, 'session': self.session,
                'worker': self.channel.hello if self.channel.connected else None,
                'worker_disconnect_reason': self.channel.disconnect_reason, 'coverage_error': self.coverage_error,
                'inference_error': self.inference_error, 'gateway_error': self.gateway.last_error if self.gateway else None,
                'ros_output': self.ros is not None, 'ros_error': getattr(self, 'ros_error', None), 'robots': robots,
                'sources': self.sources_status(), 'clients': {k: len(v) for k, v in self.clients.items()}}
