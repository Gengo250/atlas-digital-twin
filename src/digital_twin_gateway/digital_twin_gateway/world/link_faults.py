"""Communication-failure injection on the Gateway's inputs (acceptance scenario G).

Two input links can be degraded on purpose, for tests only:

    world        the lite engine's world state (ROS subscription): every robot pose, mission progress input
    perception   observation batches from the perception service (REST ingestion)

A fault has a fixed delay (seconds) and a loss probability, optionally a duration after which it clears
itself. Delayed messages are delivered in arrival order by one worker thread. ``deliver(received, ...)`` gets the
time the message ARRIVED (the Gateway's monotonic clock), so the data age the store computes includes the injected
delay: a constant delay at or above the stale threshold makes the telemetry stale even though messages keep
coming. Losses are drawn from a seeded generator, so a run with the same seed drops the same message indexes.

Injection is refused unless enabled (development environment or scenario session; ops settings
``fault_injection``); the API audits every change. Nothing here alters what the engine or Nav2 do: only what the
Gateway sees, and therefore what it may decide (commands are refused on stale telemetry, the fleet coordinator
holds without fresh data).
"""
from dataclasses import dataclass, field
import heapq
import itertools
import random
import threading
import time

CHANNELS = ('world', 'perception')


@dataclass
class Fault:
    delay_s: float = 0.
    loss: float = 0.
    until: float | None = None               # monotonic deadline; None = until cleared
    set_at: float = 0.
    counters: dict = field(default_factory=lambda: {'received': 0, 'dropped': 0, 'delayed': 0})


class LinkFaults:
    def __init__(self, timer=time.monotonic, seed=0, max_pending=20000):
        self.timer = timer
        self.faults = {}
        self.rng = random.Random(seed)
        self.lock = threading.Condition()
        self.pending = []                      # heap of (due, seq, channel, deliver, received, args)
        self.queued = {}                       # channel → messages waiting (each channel keeps its own order)
        self.seq = itertools.count()
        self.max_pending = max_pending
        self.overflow = 0
        self.last_due = {}                     # FIFO per channel: never due before the message queued ahead of it
        self.history = []                      # (wall, channel, action, settings) of the last changes
        self.thread = None

    # ------------------------------------------------------------------ control
    def set(self, channel, delay_s=0., loss=0., duration_s=None, seed=None):
        if channel not in CHANNELS:
            raise ValueError(f'unknown channel {channel!r} ({", ".join(CHANNELS)})')
        if not 0 <= delay_s <= 30 or not 0 <= loss <= 1:
            raise ValueError('delay_s must be within 0..30 s and loss within 0..1')
        now = self.timer()
        with self.lock:
            if seed is not None:
                self.rng.seed(seed)
            self.faults[channel] = Fault(float(delay_s), float(loss), None if duration_s is None else now+float(duration_s), now)
            self.history = (self.history+[(time.time(), channel, 'set', {'delay_s': delay_s, 'loss': loss, 'duration_s': duration_s})])[-50:]
            if self.thread is None:
                self.thread = threading.Thread(target=self._run, daemon=True, name='link-faults')
                self.thread.start()
        return self.state()

    def clear(self, channel=None):
        with self.lock:
            for ch in ([channel] if channel else list(self.faults)):
                if self.faults.pop(ch, None) is not None:
                    self.history = (self.history+[(time.time(), ch, 'clear', {})])[-50:]
            self.lock.notify()
        return self.state()

    def active(self, channel):
        f = self.faults.get(channel)
        if f is not None and f.until is not None and self.timer() >= f.until:
            self.faults.pop(channel, None)
            self.history = (self.history+[(time.time(), channel, 'expired', {})])[-50:]
            return None
        return f

    def state(self):
        now = self.timer()
        with self.lock:
            return {'channels': {ch: {'delay_s': f.delay_s, 'loss': f.loss, 'remaining_s': None if f.until is None else round(max(0., f.until-now), 1),
                                      'age_s': round(now-f.set_at, 1), **f.counters}
                                 for ch in CHANNELS if (f := self.active(ch)) is not None},
                    'pending': len(self.pending), 'overflow': self.overflow,
                    'history': [{'wall': w, 'channel': c, 'action': a, **s} for w, c, a, s in self.history[-10:]]}

    # ------------------------------------------------------------------ data path
    def submit(self, channel, deliver, *args):
        """Pass one message of ``channel``: delivered now, later, or dropped. Returns 'delivered' | 'delayed' | 'dropped'."""
        received = self.timer()
        with self.lock:
            f = self.active(channel)
            if f is not None or self.queued.get(channel):
                if f is not None:
                    f.counters['received'] += 1
                    if f.loss and self.rng.random() < f.loss:
                        f.counters['dropped'] += 1
                        return 'dropped'
                delay = f.delay_s if f is not None else 0.
                if delay > 0 or self.queued.get(channel):
                    # behind earlier delayed messages: keep the order (a cleared fault drains the queue first)
                    if len(self.pending) >= self.max_pending:
                        self.overflow += 1
                        return 'dropped'
                    if f is not None and delay > 0:
                        f.counters['delayed'] += 1
                    due = self.last_due[channel] = max(received+delay, self.last_due.get(channel, 0.))
                    self.queued[channel] = self.queued.get(channel, 0)+1
                    heapq.heappush(self.pending, (due, next(self.seq), channel, deliver, received, args))
                    self.lock.notify()
                    return 'delayed'
        deliver(received, *args)
        return 'delivered'

    def _run(self):
        while True:
            with self.lock:
                while not self.pending or self.pending[0][0] > self.timer():
                    timeout = None if not self.pending else max(0., self.pending[0][0]-self.timer())
                    self.lock.wait(timeout if timeout is not None else 1.)
                _, _, channel, deliver, received, args = heapq.heappop(self.pending)
                self.queued[channel] -= 1
            try:
                deliver(received, *args)
            except Exception:       # a bad message must not stop the link; the consumer logs its own errors
                pass
