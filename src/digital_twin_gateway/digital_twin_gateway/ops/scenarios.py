"""Scenario runs requested from the live Gateway (Phase 12).

A run never executes inside the live runtime: the service starts ``ops/scenario_runner.py`` as its own process
group, which launches a complete lite stack on a separate ROS domain (``scenario_domain_id``) with its own
Gateway port (``scenario_gateway_port``) and session kind ``scenario``; live robots, missions and state are not
touched. One run at a time by default (``scenario_max_parallel``: the workstation runs one full stack well).
The runner writes the run's results into ``simulation_runs``; this service tracks the process and cancels it
(SIGINT to the group, then SIGTERM).
"""
from datetime import datetime, timezone
import hashlib
import json
import logging
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import threading

from uuid import uuid4
from sqlalchemy import select
from . import schema
from .alerts import close_scenario_alerts
from .scenario_defs import DEFINITIONS, catalogue, resolve

log = logging.getLogger('atlas.ops')


def utcnow():
    return datetime.now(timezone.utc)


def run_dict(r):
    return {'id': r.id, 'scenario_id': r.scenario_id, 'variant': r.variant, 'status': r.status, 'seed': r.seed, 'started_at': r.started_at,
            'ended_at': r.ended_at, 'metrics': r.metrics, 'results': r.results, 'error': r.error, 'requested_by': r.requested_by,
            'isolation': r.isolation, 'config_sha256': (r.config or {}).get('sha256')}


class ScenarioService:
    def __init__(self, ops, settings, evidence_root=None):
        self.ops, self.settings = ops, settings
        self.processes = {}                 # run id → Popen
        self.lock = threading.Lock()
        self.evidence_root = Path(evidence_root or os.environ.get('TWIN_SCENARIO_EVIDENCE', Path.cwd()/'evidence'/'scenarios'))
        self.watcher = None
        self.stopping = threading.Event()

    def startup(self):
        """Runs left 'running' by an earlier Gateway are marked interrupted (their process is gone)."""
        if self.ops.db is None or not self.ops.db.available:
            return
        with self.ops.db.transaction() as session:
            for r in session.scalars(select(schema.SimulationRun).where(schema.SimulationRun.status.in_(('queued', 'running')))):
                r.status, r.ended_at, r.error = 'interrupted', utcnow(), 'gateway restarted while the run was active'
        self.watcher = threading.Thread(target=self._watch, daemon=True, name='scenario-watch')
        self.watcher.start()

    def shutdown(self):
        self.stopping.set()
        for run_id in list(self.processes):
            self.cancel(run_id)

    def definitions(self):
        return catalogue()

    def runs(self, scenario_id=None, limit=50):
        with self.ops.db.read() as session:
            q = select(schema.SimulationRun).order_by(schema.SimulationRun.started_at.desc()).limit(limit)
            if scenario_id:
                q = q.where(schema.SimulationRun.scenario_id == scenario_id)
            return [run_dict(r) for r in session.scalars(q)]

    def run(self, run_id):
        with self.ops.db.read() as session:
            r = session.get(schema.SimulationRun, run_id)
            return None if r is None else run_dict(r)

    def start(self, scenario_id, variant=None, seed=None, parameters=None, actor=None):
        parameters = parameters or {}
        definition = resolve(scenario_id, variant, parameters)
        with self.lock:
            alive = [r for r, p in self.processes.items() if p.poll() is None]
            if len(alive) >= self.ops.ops.scenario_max_parallel:
                raise RuntimeError(f'scenario run {alive[0]} still running (one isolated stack at a time)')
            run_id = f'{scenario_id[:24]}-{definition["variant"]}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S}-{uuid4().hex[:6]}'
            seed = seed if seed is not None else random.SystemRandom().randrange(2**31)
            out = self.evidence_root/run_id
            out.mkdir(parents=True, exist_ok=True)
            isolation = {'ros_domain_id': self.ops.ops.scenario_domain_id, 'gateway_port': self.ops.ops.scenario_gateway_port,
                         'perception_port': self.ops.ops.scenario_gateway_port+100, 'session_kind': 'scenario'}
            now = utcnow()
            sha = definition['sha256']
            with self.ops.db.transaction() as session:
                # The scenario row holds the base definition (every variant); each run keeps its resolved definition + sha.
                base = DEFINITIONS[scenario_id]
                base_sha = hashlib.sha256(json.dumps(base, sort_keys=True).encode()).hexdigest()
                stored = session.get(schema.SimulationScenario, scenario_id)
                if stored is None:
                    session.add(schema.SimulationScenario(id=scenario_id, name=base['name'][:128], definition=base,
                                                          definition_sha256=base_sha, version=1, created_at=now, updated_at=now))
                elif stored.definition_sha256 != base_sha:      # the catalogue changed since the last run of this scenario
                    stored.definition, stored.definition_sha256, stored.version, stored.updated_at = base, base_sha, stored.version+1, now
                # The run references the scenario row: insert it first (no ORM relationship orders the two inserts).
                session.flush()
                session.add(schema.SimulationRun(id=run_id, scenario_id=scenario_id, variant=definition['variant'], status='queued', seed=seed,
                                                 config=definition, isolation=isolation, started_at=now, requested_by=actor))
            (out/'definition.json').write_text(json.dumps(definition, indent=1, ensure_ascii=False))
            cmd = [sys.executable, '-m', 'digital_twin_gateway.ops.scenario_runner', '--scenario', scenario_id, '--variant', definition['variant'],
                   '--seed', str(seed), '--run-id', run_id, '--output', str(out),
                   '--parameters', json.dumps(definition['parameters'])]
            log_file = open(out/'runner.log', 'w')
            self.processes[run_id] = subprocess.Popen(cmd, stdout=log_file, stderr=subprocess.STDOUT, start_new_session=True,
                                                      env={**os.environ, 'PYTHONUNBUFFERED': '1'})
            log_file.close()
        return {'id': run_id, 'scenario_id': scenario_id, 'variant': definition['variant'], 'seed': seed, 'status': 'queued',
                'isolation': isolation, 'evidence': str(out)}

    def cancel(self, run_id):
        p = self.processes.get(run_id)
        if p is None or p.poll() is not None:
            return False
        try:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(30)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        if self.ops.db is not None:
            def job(session):
                r = session.get(schema.SimulationRun, run_id)
                if r is not None and r.status in ('queued', 'running'):
                    r.status, r.ended_at, r.error = 'cancelled', utcnow(), 'cancelled by operator'
            self.ops.db.submit(job, 'scenario')
        return True

    def _watch(self):
        while not self.stopping.wait(5):
            for run_id, p in list(self.processes.items()):
                code = p.poll()
                if code is None:
                    continue
                self.processes.pop(run_id, None)
                if self.ops.db is not None:              # the run's Gateway is gone: its open alerts end with it
                    try:
                        close_scenario_alerts(self.ops.db, run_id)
                    except Exception:
                        log.exception(f'closing the alerts of scenario run {run_id} failed')
                if code != 0 and self.ops.db is not None:
                    def job(session, run_id=run_id, code=code):
                        r = session.get(schema.SimulationRun, run_id)
                        if r is not None and r.status in ('queued', 'running'):
                            r.status, r.ended_at, r.error = 'failed', utcnow(), f'runner exited with code {code}'
                    self.ops.db.submit(job, 'scenario')
