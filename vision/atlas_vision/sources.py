"""Video sources of the perception service (Phase 9).

Kinds (``configs/sources.yaml``, or the Gateway's source configuration):

    sim_onboard  an AMR's onboard camera rendered by the camera worker from the live world state
    sim_fixed    a fixed industrial camera of the campus scene rendered the same way (calibrated by construction)
    file         a recorded video (MP4/AVI/MKV/MOV); played at its own frame rate (or ``fps``), optionally looped
    usb          a local camera (index or /dev/videoN) through OpenCV
    rtsp / http  a network stream (IP camera, MJPEG over HTTP) through OpenCV/FFmpeg

Every source returns ``SourceFrame`` objects: RGB pixels, a capture stamp and the clock it belongs to
(``sim`` for rendered frames: the engine time they show; ``wall`` for physical sources), a sequence number and,
for rendered frames, the camera header (intrinsics, pose) of that exact frame. OpenCV sources read in their own
thread and keep only the newest frame (bounded, size 1: a slow consumer never builds a backlog); a frame older
than ``max_age_s`` when the consumer asks is refused as stale. Lost connections are retried with exponential
backoff (1 s → 30 s); the status (``connecting``, ``online``, ``stale``, ``offline``, ``error``, ``disabled``) and
the last error are reported to the Gateway. A source never fabricates a frame: no frame means no detection.
``fault`` (development and scenario runs only, POST /api/v1/perception/sources/{id}/fail) makes a source behave as
disconnected: no frames, status ``offline`` with the injected error, until /restore.

Phase 15: the CONNECTION state of a source (this module) is independent of its INFERENCE state (perception.py):
a source is registered whether or not the model runs on it, an operator's "disable inference" never changes the
connection state, and ``disabled`` is derived from ``spec.enabled`` (the source itself switched off), never stored
(a stored ``disabled`` survived re-activation and showed a running camera as disabled, Bug 03).
Connection states: ``registered`` (no capture attempted yet), ``connecting``, ``online``, ``stale`` (no frame for
longer than the source's expected period allows), ``offline``, ``error``, ``unavailable`` (an onboard camera whose
robot is not in the world state: initialising or gone; no alert), ``disabled``.
"""
from dataclasses import dataclass, field
import threading
import time
import numpy as np

RENDERED = ('sim_onboard', 'sim_fixed')
PHYSICAL = ('file', 'usb', 'rtsp', 'http')
KINDS = RENDERED+PHYSICAL


@dataclass
class SourceFrame:
    source_id: str
    rgb: np.ndarray
    stamp: float                  # capture time in ``clock``
    clock: str                    # 'sim' | 'wall'
    seq: int
    captured_wall: float
    header: dict = field(default_factory=dict)


@dataclass
class SourceSpec:
    id: str
    kind: str
    label: str = ''
    robot_id: str | None = None   # sim_onboard
    camera_id: str | None = None  # sim_fixed
    path: str | None = None       # file
    device: int | str | None = None
    url: str | None = None
    width: int | None = None
    height: int | None = None
    fps: float = 3.0              # inference rate cap
    loop: bool = True             # file
    image_size: int | None = None # detector input size for this source (None: the model default)
    enabled: bool = True          # the source itself is active (captured); inference is a separate setting
    location: str | None = None   # where the camera looks / which robot carries it (display)

    @classmethod
    def parse(cls, raw):
        raw = dict(raw)
        kind = raw.get('kind')
        if kind not in KINDS:
            raise ValueError(f'source {raw.get("id")}: unknown kind {kind!r}')
        known = set(cls.__dataclass_fields__)
        unknown = set(raw)-known
        if unknown:
            raise ValueError(f'source {raw.get("id")}: unknown fields {sorted(unknown)}')
        spec = cls(**raw)
        need = {'sim_onboard': 'robot_id', 'sim_fixed': 'camera_id', 'file': 'path', 'usb': 'device', 'rtsp': 'url', 'http': 'url'}[kind]
        if getattr(spec, need) in (None, ''):
            raise ValueError(f'source {spec.id}: {kind} needs {need}')
        return spec

    @property
    def group(self):
        """Catalogue group: fixed industrial cameras, onboard AMR cameras, external (physical) sources."""
        return 'fixed' if self.kind == 'sim_fixed' else 'onboard' if self.kind == 'sim_onboard' else 'external'

    def public(self):
        from urllib.parse import urlsplit
        out = {'id': self.id, 'kind': self.kind, 'label': self.label or self.id, 'robot_id': self.robot_id, 'camera_id': self.camera_id,
               'group': self.group, 'location': self.location, 'active': self.enabled}
        if self.url:
            u = urlsplit(self.url)
            out['url'] = f'{u.scheme}://{u.hostname}{":%d" % u.port if u.port else ""}{u.path}'   # never credentials
        if self.path:
            out['path'] = self.path
        return out


class SourceStatus:
    """Connection state of one source. ``disabled`` is never stored here (see the module docstring)."""

    STALE_MIN_S = 5.

    def __init__(self):
        self.state = 'registered'
        self.last_error = None
        self.frames = 0
        self.stale = 0
        self.reconnects = 0
        self.last_frame_wall = None
        self.times = []
        self.expected_period_s = None    # set by the consumer: 1/fps it currently asks for (None: no request)

    def frame(self):
        now = time.time()
        self.frames += 1
        self.last_frame_wall = now
        self.times = [t for t in self.times if now-t < 5.]+[now]
        self.state, self.last_error = 'online', None

    def injected(self, fault):
        """Fault injection (development / scenarios): the source behaves as disconnected — no frames, status offline."""
        self.state, self.last_error = 'offline', f'injected fault: {fault}'

    def fps(self):
        return round((len(self.times)-1)/(self.times[-1]-self.times[0]), 2) if len(self.times) > 1 and self.times[-1] > self.times[0] else 0.

    def stale_after_s(self):
        """A frame older than this is no longer current: three expected periods, at least STALE_MIN_S."""
        return max(self.STALE_MIN_S, 3*(self.expected_period_s or 0.))

    def snapshot(self, active=True):
        age = None if self.last_frame_wall is None else round(time.time()-self.last_frame_wall, 2)
        state = self.state if active else 'disabled'
        if state == 'online' and age is not None and age > self.stale_after_s():
            state = 'stale'
        fps = self.fps() if age is not None and age <= self.stale_after_s() else 0.
        return {'status': state, 'last_error': self.last_error if active else None, 'frames': self.frames, 'stale_refused': self.stale,
                'reconnects': self.reconnects, 'age_s': age, 'capture_fps': fps, 'last_frame_at': self.last_frame_wall}


class OpenCVSource:
    """file / usb / rtsp / http through cv2.VideoCapture, read in a thread, newest frame only."""

    def __init__(self, spec: SourceSpec, max_age_s=1.0, opener=None):
        self.spec, self.max_age_s = spec, max_age_s
        self.status = SourceStatus()
        self.fault = None                # injected failure (str) or None
        self.opener = opener or self._open
        self.lock = threading.Condition()
        self.latest = None
        self.seq = 0
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name=f'source-{spec.id}')

    def start(self):
        self.thread.start()

    def close(self):
        self.stop_event.set()
        self.thread.join(3)

    def _open(self):
        import cv2
        s = self.spec
        if s.kind == 'file':
            cap = cv2.VideoCapture(s.path)
        elif s.kind == 'usb':
            dev = int(s.device) if str(s.device).isdigit() else s.device
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2) if isinstance(dev, int) else cv2.VideoCapture(dev)
            if s.width:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, s.width)
            if s.height:
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, s.height)
        else:
            cap = cv2.VideoCapture(s.url, cv2.CAP_FFMPEG)
        if not cap.isOpened():
            raise IOError(f'{s.kind} source could not be opened')
        return cap

    def _run(self):
        import cv2
        backoff = 1.
        while not self.stop_event.is_set():
            if not self.spec.enabled:
                self.status.state = 'registered'     # reported as disabled while the source is switched off
                self.stop_event.wait(.5)
                continue
            if self.fault:
                self.status.injected(self.fault)
                self.stop_event.wait(.5)
                continue
            try:
                self.status.state = 'connecting'
                cap = self.opener()
            except Exception as error:
                self.status.state, self.status.last_error = 'offline', str(error)[:200]
                self.stop_event.wait(backoff)
                backoff = min(backoff*2, 30.)
                self.status.reconnects += 1
                continue
            backoff = 1.
            native = cap.get(cv2.CAP_PROP_FPS) if hasattr(cap, 'get') else 0
            period = 1/(native if self.spec.kind == 'file' and native and native > 0 else 1e9)
            next_t = time.monotonic()
            while not self.stop_event.is_set() and self.spec.enabled and not self.fault:
                ok, bgr = cap.read()
                if not ok or bgr is None:
                    if self.spec.kind == 'file' and self.spec.loop and self.status.frames:
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        continue
                    self.status.state, self.status.last_error = ('offline', 'end of file' if self.spec.kind == 'file'
                                                                 else 'stream interrupted')
                    break
                now = time.time()
                with self.lock:
                    self.seq += 1
                    self.latest = SourceFrame(self.spec.id, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), now, 'wall', self.seq, now,
                                              {'width': bgr.shape[1], 'height': bgr.shape[0]})
                    self.lock.notify_all()
                self.status.frame()
                if self.spec.kind == 'file':                      # play at the file's own rate
                    next_t += period
                    self.stop_event.wait(max(0., next_t-time.monotonic()))
            try:
                cap.release()
            except Exception:
                pass
            if self.spec.kind == 'file' and not self.spec.loop and self.status.state == 'offline':
                return
            self.status.reconnects += 1
            self.stop_event.wait(backoff)

    def snapshot(self):
        return self.status.snapshot(active=self.spec.enabled)

    def read(self, timeout=2.):
        """Newest frame not yet returned, or None (no frame within ``timeout``, or stale)."""
        deadline = time.time()+timeout
        with self.lock:
            last = getattr(self, '_returned', 0)
            while (self.latest is None or self.latest.seq == last) and time.time() < deadline:
                self.lock.wait(max(0., deadline-time.time()))
            frame = self.latest
            if frame is None or frame.seq == last:
                return None
            self._returned = frame.seq
        if time.time()-frame.captured_wall > self.max_age_s:
            self.status.stale += 1
            return None
        return frame


class RenderedSource:
    """sim_onboard / sim_fixed: one capture request to the camera render worker per frame."""

    # Before the first frame, a worker that is not connected yet is starting, not a camera outage (F12.15: every
    # perception start raised and resolved a camera_disconnected alert within 2 s). Past this grace, or once frames
    # have flowed, a missing worker is an outage again.
    STARTUP_GRACE_S = 30.

    def __init__(self, spec: SourceSpec, channel, width, height, max_age_s=1.0):
        self.spec, self.channel = spec, channel
        self.width, self.height, self.max_age_s = width, height, max_age_s
        self.status = SourceStatus()
        self.created = time.monotonic()
        self.fault = None                # injected failure (str) or None
        self.present = None              # onboard: robot in the world state (True/False), None = not known yet
        self.seq = 0

    async def read(self, timeout=5., width=None, height=None, priority=None):
        """A frame of this camera at ``width`` x ``height`` (default: the source's capture size), or None."""
        from .render_worker import RenderError
        if not self.spec.enabled:
            return None
        if self.fault:
            self.status.injected(self.fault)
            return None
        if not self.channel.connected:
            if self.status.frames == 0 and time.monotonic()-self.created < self.STARTUP_GRACE_S:
                self.status.state, self.status.last_error = 'connecting', 'waiting for the camera render worker'
            else:
                self.status.state, self.status.last_error = 'offline', 'camera render worker not connected'
            return None
        if self.spec.kind == 'sim_onboard' and self.present is False:
            # The robot is not in the world state (still initialising, or removed): registered, not an outage.
            self.status.state, self.status.last_error = 'unavailable', f'{self.spec.robot_id} not in the world state'
            return None
        job = {'type': 'capture', 'width': int(width or self.width), 'height': int(height or self.height), 'night': False}
        if self.spec.kind == 'sim_onboard':
            job['robot_id'] = self.spec.robot_id
        else:
            job['camera_id'] = self.spec.camera_id
        if self.status.state == 'registered':
            self.status.state = 'connecting'
        try:
            frame = await self.channel.request(job, timeout=timeout, priority=(0 if self.spec.kind == 'sim_fixed' else 1) if priority is None else priority)
        except (RenderError, TimeoutError, OSError) as error:
            text = str(error)[:200]
            if self.spec.kind == 'sim_onboard' and 'is not in the world state' in text:
                self.status.state, self.status.last_error = 'unavailable', text
            else:
                self.status.state, self.status.last_error = 'error', text
            return None
        except Exception as error:               # asyncio.TimeoutError on older Pythons
            self.status.state, self.status.last_error = 'error', f'{error.__class__.__name__}: {error}'[:200]
            return None
        self.seq += 1
        self.status.frame()
        return SourceFrame(self.spec.id, frame.rgb, frame.sim_time, 'sim', self.seq, time.time(), frame.header)

    def snapshot(self):
        return self.status.snapshot(active=self.spec.enabled)

    def close(self):
        pass


def load_specs(raw_list):
    specs, seen = [], set()
    for raw in raw_list or ():
        spec = SourceSpec.parse(raw)
        if spec.id in seen:
            raise ValueError(f'duplicate source id {spec.id}')
        seen.add(spec.id)
        specs.append(spec)
    return specs
