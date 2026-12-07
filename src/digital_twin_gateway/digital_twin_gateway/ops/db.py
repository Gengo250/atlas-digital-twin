"""Operational database access: engine (pooled), health, and the bounded asynchronous writer.

``Database.submit(job)`` never blocks the caller (ROS callbacks, the API loop): jobs go to a bounded queue
drained by one writer thread in batched transactions. When the database is unavailable, jobs are kept in a
bounded retry buffer and retried with backoff; beyond it they are dropped and counted, and the gap (first
and last loss, count) is recorded as a ``storage_gap`` event as soon as the database is back. Reads
(``Database.read``) are synchronous and run in FastAPI's thread pool.
"""
from collections import deque
from contextlib import contextmanager
from datetime import datetime, timezone
import logging
import queue
import threading
import time
from sqlalchemy import create_engine, event, text
from sqlalchemy.exc import IntegrityError, OperationalError, SQLAlchemyError
from sqlalchemy.orm import Session, sessionmaker

log = logging.getLogger('atlas.ops.db')


def utcnow():
    return datetime.now(timezone.utc)


class Database:
    def __init__(self, url, pool_size=5, queue_size=20000, retry_buffer=5000, metrics=None, connect=True):
        self.url = url
        kwargs = {'pool_pre_ping': True, 'future': True}
        if url.startswith('postgresql'):
            kwargs.update(pool_size=pool_size, max_overflow=pool_size, pool_timeout=5, connect_args={'connect_timeout': 3})
        self.engine = create_engine(url, **kwargs)
        if url.startswith('sqlite'):
            # SQLite (tests, tools) enforces foreign keys only when asked: keep the same integrity as PostgreSQL.
            event.listen(self.engine, 'connect', lambda connection, _record: connection.execute('PRAGMA foreign_keys=ON'))
        self.sessions = sessionmaker(self.engine, expire_on_commit=False, future=True)
        self.queue = queue.Queue(maxsize=queue_size)
        self.retry = deque()
        self.retry_limit = retry_buffer
        self.metrics = metrics
        self.available = False
        self.last_error = None
        self.dropped = 0
        self.gap = None                     # (first loss, last loss, count) while unrecorded
        self.on_gap = None                  # callback(first, last, count) when a gap can be recorded
        self.stop_event = threading.Event()
        self.thread = None
        self.duplicates = 0
        if connect:
            self.check()

    # ---------------------------------------------------------------- health and reads
    def check(self):
        try:
            with self.engine.connect() as c:
                c.execute(text('select 1'))
            self.available, self.last_error = True, None
        except SQLAlchemyError as error:
            self.available, self.last_error = False, str(error).splitlines()[0][:200]
        if self.metrics:
            self.metrics.db_available.set(1 if self.available else 0)
        return self.available

    @contextmanager
    def read(self):
        with self.sessions() as session:
            yield session

    @contextmanager
    def transaction(self):
        with self.sessions.begin() as session:
            yield session

    # ---------------------------------------------------------------- asynchronous writes
    def start(self):
        if self.thread is None:
            self.thread = threading.Thread(target=self._run, name='ops-db-writer', daemon=True)
            self.thread.start()

    def stop(self, timeout=5.):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout)
        self.engine.dispose()

    def submit(self, job, kind='write'):
        """Queue ``job(session)``; returns False (and counts the loss) when the queue is full."""
        try:
            self.queue.put_nowait((kind, job))
            if self.metrics:
                self.metrics.db_queue_depth.set(self.queue.qsize())
            return True
        except queue.Full:
            self._lost(1)
            return False

    def _lost(self, n):
        self.dropped += n
        now = utcnow()
        self.gap = (self.gap[0] if self.gap else now, now, (self.gap[2] if self.gap else 0)+n)
        if self.metrics:
            self.metrics.db_dropped.inc(n)

    def flush(self, timeout=10.):
        """Wait until the queue is drained (tests, shutdown)."""
        deadline = time.monotonic()+timeout
        while (not self.queue.empty() or self.retry) and time.monotonic() < deadline:
            time.sleep(.05)
        time.sleep(.1)
        return self.queue.empty() and not self.retry

    def _run(self):
        backoff = .5
        while not self.stop_event.is_set() or not self.queue.empty():
            batch = list(self.retry)
            self.retry.clear()
            try:
                timeout = .5 if not batch else 0.
                batch.append(self.queue.get(timeout=timeout))
            except queue.Empty:
                if not batch:
                    continue
            while len(batch) < 500:
                try:
                    batch.append(self.queue.get_nowait())
                except queue.Empty:
                    break
            started = time.perf_counter()
            try:
                self._write(batch)
                if not self.available:
                    log.warning('operational database available again')
                self.available, self.last_error, backoff = True, None, .5
                if self.metrics:
                    self.metrics.db_available.set(1)
                    self.metrics.db_insert_seconds.observe(time.perf_counter()-started)
                if self.gap and self.on_gap:
                    first, last, count = self.gap
                    self.gap = None
                    try:
                        self.on_gap(first, last, count)
                    except Exception:
                        log.exception('gap callback failed')
            except (OperationalError, OSError) as error:
                self._unavailable(error, batch)
                time.sleep(backoff)
                backoff = min(backoff*2, 10.)
            except SQLAlchemyError as error:
                # A bad job (constraint, data) must not poison the batch: write one at a time, drop failures.
                if self.metrics:
                    self.metrics.db_failed.inc()
                log.warning(f'batch failed ({error.__class__.__name__}); writing jobs one by one')
                for item in batch:
                    try:
                        self._write([item])
                    except IntegrityError as e:
                        message = str(e).splitlines()[0][:200]
                        if 'unique' in message.lower() or 'duplicate key' in message.lower():
                            self.duplicates += 1           # idempotent re-delivery (stable ids)
                            if self.metrics:
                                self.metrics.db_duplicates.inc()
                        else:
                            log.warning(f'dropping a {item[0]} job: {message}')
                            self._lost(1)
                    except (OperationalError, OSError) as e:
                        self._unavailable(e, [item])
                    except SQLAlchemyError as e:
                        log.warning(f'dropping a {item[0]} job: {str(e).splitlines()[0][:200]}')
                        self._lost(1)
            if self.metrics:
                self.metrics.db_queue_depth.set(self.queue.qsize())

    def _unavailable(self, error, batch):
        if self.available or self.last_error is None:
            log.error(f'operational database unavailable: {str(error).splitlines()[0][:200]}')
        self.available, self.last_error = False, str(error).splitlines()[0][:200]
        if self.metrics:
            self.metrics.db_available.set(0)
            self.metrics.db_failed.inc()
        keep = batch[-self.retry_limit:] if self.retry_limit else []
        lost = len(batch)-len(keep)
        if lost:
            self._lost(lost)
        self.retry.extend(keep)

    # Jobs that write rows other jobs reference through a foreign key (a mission's status history and route
    # revisions, an alert's occurrences, a scenario's runs). They are flushed as soon as they run, so the rows that
    # reference them, queued after them, find them; the ORM alone does not order unrelated mappers. Every other job
    # is flushed with the batch (bulk inserts): flushing each job made a 500-job batch 500 round trips and the
    # queue fell minutes behind with three robots and perception running (acceptance A, 2026-12-07).
    PARENT_KINDS = frozenset({'mission', 'alert', 'scenario', 'session'})

    def _write(self, batch):
        with Session(self.engine) as session, session.begin():
            for kind, job in batch:
                job(session)
                if kind in self.PARENT_KINDS:
                    session.flush()
