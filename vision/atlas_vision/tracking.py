"""Multi-object tracking per video source (Phase 9): Ultralytics ByteTrack with an explicit lifecycle.

One ``SourceTracker`` per source and perception session: track ids are ``<source>:<session>:<n>`` and are
never shared between cameras (two cameras' ids say nothing about the same physical object; cross-camera
association happens in the world frame, in the Gateway, with explicit uncertainty).

ByteTrack (Ultralytics ``BYTETracker``, verified with ultralytics 8.4.212) associates detections above
``track_high_thresh`` first and recovers occluded tracks with low-score detections (>= ``track_low_thresh``);
lost tracks are kept for ``lost_seconds`` (converted to frames at the source rate) so a short occlusion or
missed detection does not create a new identity. On top of it this module keeps, per track: class (majority
vote over its observations), first/last observation time (source clock), age, observation count, state
(tentative → confirmed after ``min_hits``; lost while unmatched; removed after expiry), the last world
estimate and a velocity estimate only when it is reliable (enough span and a consistent fit).
Frames must arrive in order: an older or repeated stamp is refused. A source disconnection marks every
track lost; they expire on schedule (no identity is carried across a long gap).
"""
from collections import Counter, deque
from dataclasses import dataclass, field
from types import SimpleNamespace
import math
import numpy as np


@dataclass
class TrackerConfig:
    track_high_thresh: float = .35
    track_low_thresh: float = .1
    new_track_thresh: float = .35
    match_thresh: float = .8
    lost_seconds: float = 3.
    min_hits: int = 2
    fuse_score: bool = True
    velocity_min_span_s: float = 1.
    velocity_max_residual_m: float = .5


@dataclass
class Track:
    track_id: str
    source_id: str
    class_votes: Counter = field(default_factory=Counter)
    bbox: tuple = ()
    confidence: float = 0.
    first_seen: float = 0.
    last_seen: float = 0.
    hits: int = 0
    state: str = 'tentative'            # tentative | confirmed | lost | removed
    world: deque = field(default_factory=lambda: deque(maxlen=20))   # (t, x, y, sigma)
    matched: bool = False

    @property
    def class_name(self):
        return self.class_votes.most_common(1)[0][0] if self.class_votes else None

    @property
    def age(self):
        return self.last_seen-self.first_seen

    def position(self):
        return self.world[-1] if self.world else None

    def velocity(self, config):
        """(vx, vy) m/s from a least-squares fit of the recent world estimates, or None when unreliable."""
        if len(self.world) < 3:
            return None
        t = np.array([p[0] for p in self.world]); x = np.array([p[1] for p in self.world]); y = np.array([p[2] for p in self.world])
        if t[-1]-t[0] < config.velocity_min_span_s:
            return None
        A = np.column_stack([t-t[0], np.ones_like(t)])
        (vx, bx), rx, *_ = np.linalg.lstsq(A, x, rcond=None)
        (vy, by), ry, *_ = np.linalg.lstsq(A, y, rcond=None)
        resid = math.sqrt(((A@[vx, bx]-x)**2+(A@[vy, by]-y)**2).mean())
        if resid > config.velocity_max_residual_m:
            return None
        return float(vx), float(vy)


class _Boxes:
    """The minimal NumPy detection container BYTETracker expects (conf, cls, xywh, boolean indexing)."""

    def __init__(self, xyxy, conf, cls):
        self.xyxy = np.asarray(xyxy, np.float32).reshape(-1, 4)
        self.conf = np.asarray(conf, np.float32).reshape(-1)
        self.cls = np.asarray(cls, np.float32).reshape(-1)
        self.xywh = np.column_stack([(self.xyxy[:, 0]+self.xyxy[:, 2])/2, (self.xyxy[:, 1]+self.xyxy[:, 3])/2,
                                     self.xyxy[:, 2]-self.xyxy[:, 0], self.xyxy[:, 3]-self.xyxy[:, 1]]) if len(self.xyxy) else np.zeros((0, 4), np.float32)

    def __len__(self):
        return len(self.conf)

    def __getitem__(self, index):
        return _Boxes(self.xyxy[index], self.conf[index], self.cls[index])


class SourceTracker:
    def __init__(self, source_id, session, names, config: TrackerConfig = None, fps=3.):
        from ultralytics.trackers.byte_tracker import BYTETracker
        self.source_id, self.session, self.names = source_id, session, list(names)
        self.config = config or TrackerConfig()
        self._Byte = BYTETracker
        self.fps = max(.2, float(fps))
        self.tracks: dict[int, Track] = {}
        self.last_stamp = None
        self.refused = Counter()
        self._new()

    def _new(self):
        c = self.config
        args = SimpleNamespace(tracker_type='bytetrack', track_high_thresh=c.track_high_thresh, track_low_thresh=c.track_low_thresh,
                               new_track_thresh=c.new_track_thresh, track_buffer=max(1, int(round(c.lost_seconds*self.fps))),
                               match_thresh=c.match_thresh, fuse_score=c.fuse_score)
        self.byte = self._Byte(args)
        self.byte_args = args

    def set_rate(self, fps):
        """Observed processing rate of the source: the lost-track buffer stays ``lost_seconds`` long."""
        self.fps = max(.2, float(fps))
        self.byte.max_frames_lost = max(1, int(round(self.config.lost_seconds*self.fps)))

    def disconnected(self, stamp=None):
        for t in self.tracks.values():
            if t.state in ('tentative', 'confirmed'):
                t.state = 'lost'

    def update(self, detections, stamp):
        """Associate one frame's detections (dicts: bbox_xyxy, confidence, class_id). Returns
        (per-detection track or None, all live tracks), or None when the frame is out of order."""
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.refused['out_of_order' if stamp < self.last_stamp else 'repeated'] += 1
            return None
        if self.last_stamp is not None and stamp-self.last_stamp > 2*self.config.lost_seconds:
            # Long gap (disconnection, paused source): identities are not carried across it.
            for t in self.tracks.values():
                t.state = 'removed'
            self.tracks = {}
            self._new()
        self.last_stamp = stamp
        boxes = _Boxes([d['bbox_xyxy'] for d in detections], [d['confidence'] for d in detections],
                       [d['class_id'] for d in detections])
        rows = self.byte.update(boxes, None) if len(boxes) or self.byte.tracked_stracks or self.byte.lost_stracks else np.zeros((0, 8))
        per_detection = [None]*len(detections)
        for t in self.tracks.values():
            t.matched = False
        for row in rows:
            x0, y0, x1, y1, tid, score, cls, idx = row[:8]
            tid, idx = int(tid), int(idx)
            track = self.tracks.get(tid)
            if track is None:
                track = self.tracks[tid] = Track(f'{self.source_id}:{self.session}:{tid}', self.source_id, first_seen=stamp)
            track.bbox = (float(x0), float(y0), float(x1), float(y1))
            track.confidence = float(score)
            track.last_seen = stamp
            track.hits += 1
            track.matched = True
            track.class_votes[self.names[int(cls)]] += 1
            track.state = 'confirmed' if track.hits >= self.config.min_hits else 'tentative'
            if 0 <= idx < len(detections):
                per_detection[idx] = track
        live_ids = {t.track_id for t in self.byte.tracked_stracks} | {t.track_id for t in self.byte.lost_stracks}
        for tid, t in list(self.tracks.items()):
            if t.matched:
                continue
            if tid in live_ids and stamp-t.last_seen <= self.config.lost_seconds:
                t.state = 'lost'
            else:
                t.state = 'removed'
                del self.tracks[tid]
        return per_detection, list(self.tracks.values())
