"""Operational layer: authentication, RBAC, audit, alerts, events, occupancy, restrictions, history and recovery.

Runs on a temporary SQLite database (same SQLAlchemy models as PostgreSQL; the PostgreSQL migration is
exercised by `ops.cli migrate` against the development database)."""
from datetime import datetime, timedelta, timezone
import time
import pytest
from sqlalchemy import select
from fastapi.testclient import TestClient
from pydantic import SecretStr
from starlette.websockets import WebSocketDisconnect
from digital_twin_gateway.api.app import create_app
from digital_twin_gateway.config import Settings
from digital_twin_gateway.ops import schema
from digital_twin_gateway.ops.alerts import AlertManager
from digital_twin_gateway.ops.auth import Audit, AuthService, Principal, hash_password, verify_password
from digital_twin_gateway.ops.db import Database
from digital_twin_gateway.ops.events import EventBus, stable_id
from digital_twin_gateway.ops.missions import MissionRecorder
from digital_twin_gateway.ops.settings import OccupancyConfig, OpsSettings
from digital_twin_gateway.world.occupancy import OccupancyManager
from digital_twin_gateway.world.restrictions import RestrictionRegistry
from conftest import Runtime

TOKEN = 'service-token-for-tests-0123456789'
PASSWORDS = {'admin': 'admin-password-1', 'operador': 'operator-password-1', 'visualizador': 'viewer-password-1'}


def make_db(tmp_path):
    db = Database(f'sqlite:///{tmp_path/"ops.db"}')
    schema.Base.metadata.create_all(db.engine)
    return db


def ops_settings(tmp_path, **kw):
    return OpsSettings(database_url=SecretStr(f'sqlite:///{tmp_path/"ops.db"}'), auth_mode='required', service_token=SecretStr(TOKEN),
                       login_max_failures=3, **kw)


@pytest.fixture
def app(tmp_path):
    db = make_db(tmp_path)
    auth = AuthService(OpsSettings(), db, Audit(None))
    with db.transaction() as session:
        auth.create_user(session, 'admin', PASSWORDS['admin'], ['ADMIN'])
        auth.create_user(session, 'operador', PASSWORDS['operador'], ['OPERATOR'])
        auth.create_user(session, 'visualizador', PASSWORDS['visualizador'], ['VIEWER'])
    db.engine.dispose()
    application = create_app(Settings(), Runtime, ops_settings=ops_settings(tmp_path))
    return application


def login(client, user):
    r = client.post('/api/v1/auth/login', json={'username': user, 'password': PASSWORDS[user]})
    assert r.status_code == 200, r.text
    return r


# ------------------------------------------------------------------------------------------ passwords
def test_password_hash_is_argon2_and_never_plaintext():
    h = hash_password('a-long-password')
    assert h.startswith('$argon2') and 'a-long-password' not in h
    assert verify_password(h, 'a-long-password') and not verify_password(h, 'wrong-password')
    with pytest.raises(ValueError):
        hash_password('short')


# ------------------------------------------------------------------------------------------ authentication
def test_login_sets_httponly_cookie_and_protects_routes(app):
    with TestClient(app) as client:
        assert client.get('/api/v1/health').status_code == 200            # liveness stays public
        assert client.get('/api/v1/world').status_code == 401
        r = login(client, 'visualizador')
        cookie = r.headers['set-cookie']
        assert 'HttpOnly' in cookie and 'SameSite=lax' in cookie.replace('Lax', 'lax')
        assert r.json()['user']['roles'] == ['VIEWER']
        assert client.get('/api/v1/world').status_code == 200
        assert client.get('/api/v1/auth/me').json()['user']['username'] == 'visualizador'
        client.post('/api/v1/auth/logout')
        assert client.get('/api/v1/world').status_code == 401              # revoked server-side


def test_wrong_password_rate_limited_and_audited_without_secrets(app):
    with TestClient(app) as client:
        for _ in range(3):
            assert client.post('/api/v1/auth/login', json={'username': 'admin', 'password': 'not-the-password'}).status_code == 401
        assert client.post('/api/v1/auth/login', json={'username': 'admin', 'password': PASSWORDS['admin']}).status_code == 429
        ops = app.state.ops
        ops.db.flush()
        with ops.db.read() as session:
            rows = session.query(schema.AuditLog).all()
        assert any(r.action == 'login' and r.result == 'failure' for r in rows)
        assert any(r.result == 'locked' for r in rows)
        text = repr([(r.detail, r.target_id) for r in rows])
        assert 'not-the-password' not in text and PASSWORDS['admin'] not in text


def test_expired_and_deactivated_sessions_are_rejected(app):
    with TestClient(app) as client:
        login(client, 'operador')
        assert client.get('/api/v1/world').status_code == 200
        ops = app.state.ops
        with ops.db.transaction() as session:
            for s in session.query(schema.AuthSession).all():
                s.expires_at = datetime.now(timezone.utc)-timedelta(seconds=1)
        ops.auth.cache.clear()
        assert client.get('/api/v1/world').status_code == 401
        login(client, 'operador')
        admin = TestClient(app)
        login(admin, 'admin')
        users = {u['username']: u for u in admin.get('/api/v1/admin/users').json()}
        assert admin.patch(f"/api/v1/admin/users/{users['operador']['id']}", json={'active': False}).status_code == 200
        assert client.get('/api/v1/world').status_code == 401              # deactivation revokes immediately


# ------------------------------------------------------------------------------------------ RBAC
def test_role_permissions_on_rest_websocket_and_ingest(app):
    with TestClient(app) as client:
        login(client, 'visualizador')
        assert client.post('/api/v1/missions', json={'robot_id': 'amr_01', 'destination': 'dock_01'}).status_code == 403
        assert client.post('/api/v1/obstacles', json={'kind': 'box', 'x': 0, 'y': 0, 'yaw': 0}).status_code == 403
        assert client.get('/api/v1/admin/users').status_code == 403
        assert client.post('/api/v1/perception/observations', json={'source_id': 'x'}).status_code == 403
        assert client.put('/api/v1/perception/mode', json={'mode': 'visual'}).status_code == 403
        with client.websocket_connect('/ws/v1/world') as ws:                # viewers may watch
            assert ws.receive_json()['protocol_version'] == '1.0'
        op = TestClient(app)
        login(op, 'operador')
        assert op.post('/api/v1/missions', json={'robot_id': 'amr_01', 'destination': 'dock_01'}).status_code == 503   # allowed; no ROS
        assert op.get('/api/v1/admin/audit').status_code == 403
        anon = TestClient(app)
        with pytest.raises(WebSocketDisconnect) as closed:
            with anon.websocket_connect('/ws/v1/world') as ws:
                ws.receive_json()
        assert closed.value.code == 4401
        service = TestClient(app, headers={'Authorization': f'Bearer {TOKEN}'})
        r = service.post('/api/v1/perception/observations', json={'source_id': 'fixed:cam_06', 'source_type': 'sim_fixed', 'sim_time': 1.0,
                                                                  'frame_seq': 1, 'coverage': {}, 'observations': []})
        assert r.status_code == 200
        assert TestClient(app, headers={'Authorization': 'Bearer wrong'}).get('/api/v1/world').status_code == 401


def test_mutations_from_foreign_origins_are_refused(app):
    with TestClient(app) as client:
        login(client, 'operador')
        r = client.post('/api/v1/missions', json={'robot_id': 'amr_01', 'destination': 'dock_01'}, headers={'Origin': 'https://evil.test'})
        assert r.status_code == 403


def test_last_admin_cannot_be_removed(app):
    with TestClient(app) as client:
        login(client, 'admin')
        users = {u['username']: u for u in client.get('/api/v1/admin/users').json()}
        r = client.patch(f"/api/v1/admin/users/{users['admin']['id']}", json={'roles': ['VIEWER']})
        assert r.status_code == 409


# ------------------------------------------------------------------------------------------ alerts
def test_alert_dedup_ack_does_not_resolve_and_rate_limit():
    settings = OpsSettings(alert_suppress_s=0, alert_rate_per_min=2)
    events = EventBus('s')
    alerts = AlertManager(settings, events=events, session_id='s')
    a = alerts.raise_alert('corridor_blocked', 'c1', 'x')
    b = alerts.raise_alert('corridor_blocked', 'c1', 'x')
    assert a['id'] == b['id'] and b['occurrences'] == 2
    acked = alerts.acknowledge(a['id'], Principal.make('u', 'op', ['OPERATOR']), 'visto')
    assert acked['status'] == 'ACKNOWLEDGED' and acked['acknowledged_by'] == 'op'
    assert alerts.active()[0]['status'] == 'ACKNOWLEDGED'                  # still open: condition not cleared
    alerts.raise_alert('camera_disconnected', 'cam', 'y')
    assert alerts.raise_alert('battery_low', 'amr_01', 'z') is None        # third new alert in a minute: suppressed
    assert alerts.suppressed == 1
    resolved = alerts.resolve('corridor_blocked', 'c1', 'liberado')
    assert resolved['status'] == 'RESOLVED' and resolved['resolution'] == 'liberado'
    kinds = [e.event_type for e in events.latest()]
    assert kinds.count('alert_created') == 2 and 'alert_acknowledged' in kinds and 'alert_resolved' in kinds


def test_alert_api_ack_requires_operator(app):
    with TestClient(app) as client:
        ops = app.state.ops
        alert = ops.alerts.raise_alert('corridor_blocked', 'spine_west#02', 'Corredor bloqueado')
        login(client, 'visualizador')
        assert client.get('/api/v1/alerts/active').json()[0]['id'] == alert['id']
        assert client.post(f"/api/v1/alerts/{alert['id']}/ack", json={}).status_code == 403
        login(client, 'operador')
        r = client.post(f"/api/v1/alerts/{alert['id']}/ack", json={'comment': 'equipe a caminho'})
        assert r.status_code == 200 and r.json()['status'] == 'ACKNOWLEDGED'
        ops.db.flush()
        page = client.get('/api/v1/alerts', params={'status': 'ACKNOWLEDGED'}).json()
        assert page['total'] == 1 and page['items'][0]['acknowledged_by'] == 'operador'


# ------------------------------------------------------------------------------------------ events
def test_event_ids_are_stable_and_duplicates_ignored():
    bus = EventBus('s')
    first = bus.emit('object_detected', source='computer_vision', source_id='cam', source_seq=7)
    assert first.event_id == stable_id('cam', 7, 'object_detected')
    assert bus.emit('object_detected', source='computer_vision', source_id='cam', source_seq=7) is None
    now = datetime.now(timezone.utc)
    bus.emit('zone_occupied', source='computer_vision', source_id='cam2', observed_at=now)
    late = bus.emit('zone_cleared', source='computer_vision', source_id='cam2', observed_at=now-timedelta(seconds=5))
    assert late.payload['late'] is True and bus.duplicates == 1


def test_history_events_filter_paginate_and_export_csv(app):
    with TestClient(app) as client:
        ops = app.state.ops
        for i in range(5):
            ops.events.emit('zone_occupied', source='computer_vision', entity_id=f'z{i % 2}', source_id='cam', source_seq=i)
        ops.db.flush()
        login(client, 'visualizador')
        page = client.get('/api/v1/history/events', params={'type': 'zone_occupied', 'limit': 2}).json()
        assert page['total'] == 5 and len(page['items']) == 2
        only = client.get('/api/v1/history/events', params={'type': 'zone_occupied', 'entity_id': 'z1'}).json()
        assert only['total'] == 2
        csv_text = client.get('/api/v1/history/events', params={'type': 'zone_occupied', 'format': 'csv'})
        assert csv_text.headers['content-type'].startswith('text/csv')
        assert csv_text.text.splitlines()[0].startswith('event_id,event_type') and len(csv_text.text.splitlines()) == 6
        assert client.get('/api/v1/history/events', params={'from': 'yesterday'}).status_code == 422


# ------------------------------------------------------------------------------------------ occupancy
class Z:
    """Rectangular test zone (duck-typed atlas_scene.zones.Zone)."""
    def __init__(self, id, x0, y0, x1, y1, width=2.0):
        self.id, self.kind, self.capacity, self.width, self.parent = id, 'segment', 1, width, None
        self.polygon = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
        import numpy as np
        xs, ys = np.meshgrid(np.linspace(x0+.25, x1-.25, 6), np.linspace(y0+.25, y1-.25, 3))
        self.samples = np.column_stack([xs.ravel(), ys.ravel()])

    def contains(self, x, y, margin=0.):
        (x0, y0), _, (x1, y1), _ = self.polygon
        return x0-margin <= x <= x1+margin and y0-margin <= y <= y1+margin

    @property
    def centre(self):
        (x0, y0), _, (x1, y1), _ = self.polygon
        return (x0+x1)/2, (y0+y1)/2


def batch(t, seq, objects=(), coverage=1.0, source='cam'):
    return {'source_id': source, 'source_type': 'sim_fixed', 'session': 's', 'frame_seq': seq, 'sim_time': t, 'captured_wall': t,
            'calibration_valid': True, 'coverage': {'aisle': coverage}, 'observations': [
                {'track_id': f'{source}:s:{i}', 'class_name': c, 'confidence': .9, 'x': x, 'y': y, 'sigma_m': .2}
                for i, (c, x, y) in enumerate(objects)]}


def run(manager, start, end, objects=(), coverage=1.0, step=.25, seq0=0):
    t, seq = start, seq0
    while t <= end+1e-9:
        manager.ingest(batch(t, seq, objects, coverage))
        manager.evaluate(t)
        t, seq = t+step, seq+1
    return seq


def test_static_object_blocks_after_confirmation_and_clears_with_hysteresis():
    cfg = OccupancyConfig()
    m = OccupancyManager([Z('aisle', 0, -1, 10, 1)], cfg)
    seq = run(m, 0, 2, [('pallet', 5, 0)])
    assert m.status['aisle'].state in ('OCCUPIED', 'FREE')                # not yet blocked (confirmation time)
    seq = run(m, 2.25, cfg.blockage_confirm_s+2, [('pallet', 5, 0)], seq0=seq)
    assert m.status['aisle'].state == 'BLOCKED'
    assert m.virtual_obstacles() and m.virtual_obstacles()[0].class_name == 'pallet'
    # A camera that stops seeing the zone (coverage 0) never frees it.
    t = cfg.blockage_confirm_s+2.25
    seq = run(m, t, t+5, [], coverage=0., seq0=seq)
    assert m.status['aisle'].state in ('BLOCKED', 'STALE')
    # Observed absence frees it only after the drop and clearance times.
    t += 5.25
    seq = run(m, t, t+1, [], coverage=1., seq0=seq)
    assert m.status['aisle'].state != 'FREE'
    run(m, t+1.25, t+cfg.track_expiry_s*2.5+cfg.clearance_confirm_s+2, [], coverage=1., seq0=seq)
    assert m.status['aisle'].state == 'FREE'


def test_free_zone_seen_in_part_reports_its_partial_coverage():
    """A zone counts as observed from min_coverage on; FREE then describes only the visible part, so the snapshot and
    the world-state model carry the coverage and flag blind spots (4 of the 5 missed blockage events, docs/subsystems/perception.md, blockage-event evaluation).
    The state itself does not depend on it."""
    from digital_twin_gateway.world.models import ZoneOccupancy
    cfg = OccupancyConfig()
    m = OccupancyManager([Z('aisle', 0, -1, 10, 1)], cfg)
    seq = run(m, 0, cfg.clearance_confirm_s+1, [], coverage=.45)
    zone = next(z for z in m.snapshot()['zones'] if z['id'] == 'aisle')
    assert zone['state'] == 'FREE' and zone['coverage'] == .45 and zone['partial_coverage']
    ZoneOccupancy.model_validate(zone)
    run(m, cfg.clearance_confirm_s+1.25, cfg.clearance_confirm_s+3, [], coverage=.95, seq0=seq)
    zone = next(z for z in m.snapshot()['zones'] if z['id'] == 'aisle')
    assert zone['state'] == 'FREE' and zone['coverage'] == .95 and not zone['partial_coverage']
    t = cfg.clearance_confirm_s+3+cfg.observation_expiry_s+1           # no current source: no coverage figure
    m.evaluate(t)
    zone = next(z for z in m.snapshot()['zones'] if z['id'] == 'aisle')
    assert zone['state'] == 'STALE' and zone['coverage'] is None and not zone['partial_coverage']


def test_blocking_pallet_hidden_by_a_person_in_front_of_it_is_not_released():
    """Regression (scenario abc_aisle_blockage C, 2026-12-07): a worker standing between the camera and a pallet hid
    it for more than the drop time; the pallet was dropped as observed absent and the visual restriction released
    while the pallet was still there. Missing detections next to a person are not observed absence."""
    cfg = OccupancyConfig()
    m = OccupancyManager([Z('aisle', 0, -1, 10, 1)], cfg)
    seq = run(m, 0, cfg.blockage_confirm_s+2, [('pallet', 5, 0)])
    assert m.status['aisle'].state == 'BLOCKED'
    t = cfg.blockage_confirm_s+2.25
    while t <= cfg.blockage_confirm_s+22.25:                              # only the person (own track) is detected
        b = batch(t, seq, [('person', 5.8, 0.3)])
        b['observations'][0]['track_id'] = 'cam:s:person'
        m.ingest(b)
        m.evaluate(t)
        t, seq = t+.25, seq+1
    t = cfg.blockage_confirm_s+2.25
    assert m.status['aisle'].state == 'BLOCKED' and m.virtual_obstacles()
    assert any(o.class_name == 'pallet' for o in m.objects.values())
    # The pallet reappears under a NEW track (the tracker lost it): it is the same held object, not a duplicate.
    held = next(o.id for o in m.objects.values() if o.class_name == 'pallet')
    b = batch(t, seq, [('pallet', 5.05, 0.)])
    b['observations'][0]['track_id'] = 'cam:s:pallet-again'
    m.ingest(b)
    m.evaluate(t)
    t, seq = t+.25, seq+1
    assert [o.id for o in m.objects.values() if o.class_name == 'pallet'] == [held]
    # The person leaves and the zone is seen empty: the pallet's absence is now observed and the zone clears.
    t += 20.25
    run(m, t, t+cfg.track_expiry_s*2.5+cfg.clearance_confirm_s+4, [], seq0=seq)
    assert m.status['aisle'].state == 'FREE' and not m.virtual_obstacles()


def test_blocking_pallet_next_to_a_fleet_robot_is_not_released():
    cfg = OccupancyConfig()
    m = OccupancyManager([Z('aisle', 0, -1, 10, 1)], cfg)
    seq = run(m, 0, cfg.blockage_confirm_s+2, [('pallet', 5, 0)])
    m.set_robot_poses({'amr_01': (6.2, 0.)})                             # the robot itself stands in front of it
    t = cfg.blockage_confirm_s+2.25
    run(m, t, t+15, [], seq0=seq)
    assert m.status['aisle'].state == 'BLOCKED'


def test_person_crossing_occupies_but_never_blocks():
    cfg = OccupancyConfig()
    m = OccupancyManager([Z('aisle', 0, -1, 10, 1)], cfg)
    t, seq = 0., 0
    for k in range(40):                                                    # walks along the aisle at 1 m/s
        m.ingest(batch(t, seq, [('person', 1+k*.25, 0)]))
        m.evaluate(t)
        t, seq = t+.25, seq+1
    assert m.status['aisle'].state == 'OCCUPIED'
    assert not m.virtual_obstacles()


def test_out_of_order_frames_are_refused():
    m = OccupancyManager([Z('aisle', 0, -1, 10, 1)], OccupancyConfig())
    assert m.ingest(batch(5., 10)) == 0
    assert m.ingest(batch(4., 9)) is None
    assert m.ingest(batch(5.5, 10)) is None                                # repeated frame number


# ------------------------------------------------------------------------------------------ restrictions
def test_restrictions_effective_by_mode_manual_and_expiry():
    clock = [100.]
    reg = RestrictionRegistry(wall=lambda: clock[0])
    reg.update('SIMULATION_OBSTACLE', {'c1': {'obs_1'}}, {'obs_1': {'reason': 'pallet', 'confidence': 1.}})
    reg.update('VISUAL_OCCUPANCY', {'c2': {'vobj_1'}}, {'vobj_1': {'reason': 'visual pallet', 'confidence': .8}}, expiry_s=10)
    assert set(reg.effective('telemetry')) == {'c1'}
    assert set(reg.effective('visual')) == {'c2'}
    assert set(reg.effective('combined')) == {'c1', 'c2'}
    reg.close_manual('c3', 'manutenção', 'op')
    assert 'c3' in reg.effective('telemetry') and 'c3' in reg.effective('visual')
    assert reg.open_manual('c3') and 'c3' not in reg.effective('combined')
    clock[0] += 11
    reg.expire()
    assert set(reg.effective('combined')) == {'c1'}
    created, removed = reg.update('SIMULATION_OBSTACLE', {})
    assert removed and not reg.effective('combined')


# ------------------------------------------------------------------------------------------ missions: restart recovery
def test_restart_marks_unfinished_missions_interrupted_never_completed(tmp_path):
    db = make_db(tmp_path)
    now = datetime.now(timezone.utc)
    with db.transaction() as session:
        for mid, status in (('m1', 'active'), ('m2', 'waiting'), ('m3', 'succeeded')):
            session.add(schema.MissionRecord(id=mid, session_id='old', robot_id='amr_01', destination='dock_01', strategy='graph', status=status,
                                             created_at=now, updated_at=now))
    recorder = MissionRecorder(db, EventBus('new'), session_id='new', settings=OpsSettings())
    recorder.recover_interrupted()
    with db.read() as session:
        rows = {r.id: r for r in session.query(schema.MissionRecord).all()}
    assert rows['m1'].status == 'failed' and rows['m1'].interrupted
    assert rows['m2'].status == 'failed' and rows['m2'].interrupted
    assert rows['m3'].status == 'succeeded' and not rows['m3'].interrupted


# ------------------------------------------------------------------------------------------ readiness, metrics, config
def test_ready_metrics_and_geometry_is_not_editable(app):
    with TestClient(app) as client:
        r = client.get('/api/v1/ready')
        assert r.status_code in (200, 503) and r.json()['checks']['database'] == 'online'
        metrics = client.get('/api/v1/metrics')
        assert metrics.status_code == 200 and 'atlas_http_requests_total' in metrics.text
        assert 'route="/api/v1/ready"' in metrics.text                      # route template label, not raw URLs
        login(client, 'admin')
        entities = client.get('/api/v1/config/entities', params={'kind': 'station'}).json()
        assert entities, 'scene entities are seeded'
        e = entities[0]
        bad = client.patch(f"/api/v1/config/entities/{e['id']}", json={'version': e['version'], 'changes': {'attributes': {'x': 1}}})
        assert bad.status_code == 422 and 'geometry' in bad.json()['detail']
        ok = client.patch(f"/api/v1/config/entities/{e['id']}", json={'version': e['version'], 'changes': {'label': 'Doca A'}})
        assert ok.status_code == 200 and ok.json()['version'] == e['version']+1
        stale = client.patch(f"/api/v1/config/entities/{e['id']}", json={'version': e['version'], 'changes': {'label': 'B'}})
        assert stale.status_code == 409
        src = client.post('/api/v1/config/sources', json={'id': 'lab_rtsp', 'kind': 'rtsp', 'config': {'url': 'rtsp://user:secret@10.0.0.5/s1'}})
        assert src.status_code == 201 and 'secret' not in src.text
        viewer = TestClient(app)
        login(viewer, 'visualizador')
        assert 'secret' not in viewer.get('/api/v1/config/sources').text
        assert viewer.get('/api/v1/internal/sources/lab_rtsp').status_code == 403


def test_mission_tick_measures_energy_and_distance_from_battery_model():
    from types import SimpleNamespace
    from digital_twin_gateway.world.models import Battery
    rec = MissionRecorder(None, EventBus('s'), session_id='s', settings=OpsSettings())
    mission = SimpleNamespace(id='m1', robot_id='amr_01', destination='dock_01', strategy='graph', status='active', detail=None,
                              waiting_for=None, waiting_on=None, route=None, recoveries=0, yields=0, distance_remaining_m=None)
    rec.on_update(mission)

    def amr(x, energy):
        b = Battery(percent=energy/10, charging=False, energy_wh=energy, capacity_wh=1000, remaining_s=None, level='ok', sim_time=0)
        return SimpleNamespace(id='amr_01', type='amr', x=x, y=0., battery=b)
    for k, (x, energy) in enumerate([(0., 900.), (1., 899.9), (2., 899.7), (2.5, 899.75)]):   # last: charging raises it
        rec.tick(10.+k, [amr(x, energy)], {'amr_01': mission})
    st = rec.stats['m1']
    assert st['travelled'] == pytest.approx(2.5) and st['energy'] == pytest.approx(.3)


# ------------------------------------------------------------------------------------------ scenarios
def test_scenario_start_records_catalogue_row_before_the_run(tmp_path, monkeypatch):
    """Regression: the run row references simulation_scenarios; the first run of a scenario must insert both
    (foreign keys enforced, as on PostgreSQL) and later runs reuse the row; the subprocess is not started here."""
    import subprocess
    from types import SimpleNamespace
    from digital_twin_gateway.ops.scenarios import ScenarioService
    db = make_db(tmp_path)
    db.available = True
    started = []

    class FakePopen:
        def __init__(self, cmd, **kw):
            started.append(cmd)
            self.pid = 0

        def poll(self):
            return 0
    monkeypatch.setattr(subprocess, 'Popen', FakePopen)
    ops = SimpleNamespace(db=db, ops=SimpleNamespace(scenario_max_parallel=1, scenario_domain_id=57, scenario_gateway_port=8010))
    service = ScenarioService(ops, None, evidence_root=tmp_path/'evidence')
    first = service.start('abc_corridor_blockage', 'A', seed=7, actor='operador')
    second = service.start('abc_corridor_blockage', 'C', seed=7, actor='operador')
    assert len(started) == 2 and '--variant' in started[1] and 'C' in started[1]
    with db.read() as session:
        scenario = session.get(schema.SimulationScenario, 'abc_corridor_blockage')
        assert scenario.version == 1 and set(scenario.definition['variants']) == {'A', 'B', 'C'}
        runs = {r.id: r for r in session.query(schema.SimulationRun)}
    assert set(runs) == {first['id'], second['id']}
    assert runs[second['id']].config['variant'] == 'C' and runs[second['id']].config['sha256'] != runs[first['id']].config['sha256']
    assert (tmp_path/'evidence'/first['id']/'definition.json').exists()


# ------------------------------------------------------------------------------------------ graph geometry
def test_lane_path_from_campus_router_lanes():
    """Regression: CampusRouter.lanes() gives connection → (a, b, width, corridor); /graph/connections returned
    empty paths for every connection (console map without connections, manual restriction 'route_ahead' failed)."""
    from digital_twin_gateway.ops.runtime import _lane_meta, _lane_path
    lanes = {'n1--n2': ((1.0, 2.0), (4.5049, 2.0), 1.8, 'spine_west')}
    assert _lane_path(lanes, 'n1--n2') == ((1.0, 2.0), (4.5, 2.0))
    assert _lane_meta(lanes, 'n1--n2') == {'width': 1.8, 'corridor': 'spine_west'}
    assert _lane_path(lanes, 'missing') == ()
    assert _lane_path({'x': {'a': (0, 0), 'b': (1, 1)}}, 'x') == ((0.0, 0.0), (1.0, 1.0))


def test_graph_connections_of_the_real_campus_graph_have_geometry():
    from pathlib import Path
    pytest.importorskip('amr_route_planner')
    from digital_twin_gateway.ops.runtime import _lane_path
    from digital_twin_gateway.world.registration import load as load_registration
    from digital_twin_gateway.world.routing import MissionRouting, RoutingUnavailable
    root = Path(__file__).resolve().parents[3]
    try:
        routing = MissionRouting(root/'src/atlas_scene/config/atlas_campus.scene.json',
                                 load_registration(root/'src/amr_navigation/maps/campus_registration.json'))
    except RoutingUnavailable as error:
        pytest.skip(f'campus routing unavailable here: {error}')
    paths = {c: _lane_path(routing.lanes, c) for c in routing.lanes}
    assert len(paths) > 100 and all(len(p) == 2 and p[0] != p[1] for p in paths.values())


def test_new_mission_history_is_never_lost_to_foreign_key_order(tmp_path):
    """Regression (found in acceptance H): the first status row of a new mission was queued before the mission
    row; batches then failed on the foreign key and the history row was dropped (recorded as a storage gap)."""
    from types import SimpleNamespace
    db = make_db(tmp_path)
    db.start()
    try:
        rec = MissionRecorder(db, EventBus('s'), session_id='s', settings=OpsSettings())
        for i, status in enumerate(['rejected', 'active', 'failed']):
            rec.on_update(SimpleNamespace(id=f'm{i}', robot_id='amr_01', destination='dock_01', strategy='graph', status=status,
                                          detail='x', waiting_for=None, waiting_on=None, route=None, recoveries=0, yields=0,
                                          distance_remaining_m=None, created_at=datetime.now(timezone.utc)))
        assert db.flush()
        with db.read() as session:
            history = session.query(schema.MissionStatusHistory).count()
            missions = session.query(schema.MissionRecord).count()
        assert missions == 3 and history == 3 and db.dropped == 0 and db.gap is None
    finally:
        db.stop()


def test_register_model_with_evaluations_respects_foreign_key(tmp_path, monkeypatch):
    """Regression (found registering B2): the evaluation rows were inserted before the model row and the foreign key
    refused the whole registration."""
    import json
    from digital_twin_gateway.ops import cli
    db = make_db(tmp_path)
    ckpt, metrics = tmp_path/'best.pt', tmp_path/'metrics.json'
    ckpt.write_bytes(b'weights')
    metrics.write_text(json.dumps({'kind': 'detection', 'splits': {'val_selection': {'map50': .8}, 'test_fixed': {'map50': .7}}}))
    monkeypatch.setenv('TWIN_DATABASE_URL', f'sqlite:///{tmp_path/"ops.db"}')
    cli.main(['register-model', '--checkpoint', str(ckpt), '--version', 'v1', '--metrics', str(metrics), '--status', 'validated'])
    with db.read() as session:
        assert session.query(schema.ModelVersion).count() == 1
        assert sorted(e.split for e in session.query(schema.EvaluationResult)) == ['test_fixed', 'val_selection']
    metrics.write_text(json.dumps({'splits': {'a_split_name_that_is_too_long': {}}}))
    with pytest.raises(SystemExit):
        cli.main(['register-model', '--checkpoint', str(ckpt), '--version', 'v2', '--metrics', str(metrics)])


def test_perception_service_silence_raises_and_resolves_an_alert(app, monkeypatch):
    """The perception service stops reporting: an inference_unavailable alert after 20 s (never before the service
    was seen once), resolved when it reports again."""
    with TestClient(app):
        ops = app.state.ops
        clock = {'t': 1000.}
        monkeypatch.setattr('digital_twin_gateway.ops.runtime.time.time', lambda: clock['t'])
        ops._perception_health()
        assert not [a for a in ops.alerts.active() if a['type'] == 'inference_unavailable']     # never seen: no alert
        ops.source_report({'sources': [], 'inference': {'available': True}})
        ops._perception_health()
        clock['t'] += 10.                                                                    # stale: still no alert
        ops._perception_health()
        assert not [a for a in ops.alerts.active() if a['type'] == 'inference_unavailable']
        clock['t'] += 15.
        ops._perception_health()
        raised = [a for a in ops.alerts.active() if a['type'] == 'inference_unavailable']
        assert len(raised) == 1 and raised[0]['status'] == 'OPEN'
        ops.source_report({'sources': [], 'inference': {'available': True}})
        ops._perception_health()
        assert not [a for a in ops.alerts.active() if a['type'] == 'inference_unavailable' and a['status'] != 'RESOLVED']


def test_write_batches_are_bulk_inserts_except_parent_rows(tmp_path, monkeypatch):
    """Regression (acceptance A, 2026-12-07): flushing after every job made each 500-job batch 500 round trips; with
    three robots and perception running the write queue grew to ~6900 jobs (history ~60 s behind). Only jobs that
    write rows referenced by later jobs (missions, alerts, scenarios, sessions) are flushed on their own; the rest are
    flushed once with the batch (PostgreSQL then sends them as batched inserts)."""
    from sqlalchemy.orm import Session
    db = make_db(tmp_path)
    flushes = []
    original = Session.flush
    monkeypatch.setattr(Session, 'flush', lambda self, *a, **k: (flushes.append(1), original(self, *a, **k))[1])
    now = datetime.now(timezone.utc)
    snap = lambda i: lambda s: s.add(schema.WorldSnapshot(session_id='s', seq=i, at=now, sim_time=float(i), payload={}))
    db._write([('snapshot', snap(i)) for i in range(400)])
    assert len(flushes) <= 2, len(flushes)
    flushes.clear()
    db._write([('session', snap(1000)), ('snapshot', snap(1001)), ('mission', snap(1002)), ('snapshot', snap(1003))])
    assert 2 <= len(flushes) <= 3
    with db.read() as session:
        assert session.query(schema.WorldSnapshot).count() == 404


def test_mission_progress_feedback_is_throttled_but_changes_and_end_are_written_at_once():
    """Regression (acceptance A, 2026-12-07): every Nav2 feedback (~20 Hz per robot) rewrote the mission row; the
    operational database held 255 000 UPDATEs for 46 missions and final statuses reached it ~40 s late. Progress-only
    updates are now written at most every ``progress_write_s``; status, waiting, recovery and route changes and the end
    are written immediately."""
    from types import SimpleNamespace
    jobs = []
    db = SimpleNamespace(submit=lambda job, kind: jobs.append(kind))
    rec = MissionRecorder(db, None, session_id='s', settings=OpsSettings())
    clock = [100.0]
    rec.clock = lambda: clock[0]
    mission = lambda status, remaining, recoveries=0: SimpleNamespace(
        id='m1', robot_id='amr_01', destination='dock_01', strategy='graph', status=status, detail=None, waiting_for=None,
        waiting_on=None, route=None, recoveries=recoveries, yields=0, distance_remaining_m=remaining, created_at=datetime.now(timezone.utc))
    rec.on_update(mission('active', 30.))                     # first: written
    for i in range(40):                                       # 40 feedbacks within 1 s: not written
        clock[0] += .025
        rec.on_update(mission('active', 30.-i*.05))
    assert jobs.count('mission') == 1
    clock[0] += 1.2                                           # progress after the interval: written once
    rec.on_update(mission('active', 27.))
    rec.on_update(mission('active', 26.9))
    assert jobs.count('mission') == 2
    rec.on_update(mission('recovering', 26.9, recoveries=1))  # status change: at once
    rec.on_update(mission('succeeded', 0.))                   # end: at once, whatever the interval
    assert jobs.count('mission') == 4


def test_scenario_blockade_is_accepted_by_the_engine_and_closes_the_lane():
    """Regression (acceptance C, 2026-12-07): obstacles of a scenario blockade were spaced 0.02 m apart; the engine
    keeps 0.04 m between objects, so only the first pallet was placed and a wide lane stayed open. The blockade now
    spreads the objects over the corridor width with equal gaps (each narrower than the lane's minimum free width)."""
    import json, math
    from pathlib import Path
    pytest.importorskip('amr_lite_sim')
    from atlas_scene.scene import Scene
    from amr_lite_sim import robot_model
    from amr_lite_sim.world import World
    from digital_twin_gateway.ops.scenario_runner import blockade
    path = Path(__file__).resolve().parents[2]/'atlas_scene/config/atlas_campus.scene.json'
    raw = json.loads(path.read_text())
    size = raw['obstacle_catalogue']['pallet']
    import yaml
    min_free = yaml.safe_load((path.parents[2]/'amr_route_planner/config/campus_routing.yaml').read_text())['campus']['lane_min_free_width_m']
    world = World(Scene.load(path), robot_model.load(), 'empty', robots=['amr_01'])
    for x, y, heading, corridor in ((-1., 10.5, math.pi/2, 'spine_west'), (27., 5., -math.pi/2, 'aisle_s_e27')):
        spots = blockade(raw, x, y, heading, size, 2)
        for ox, oy, yaw in spots:
            obstacle, reason = world.add_obstacle('pallet', ox, oy, yaw)
            assert obstacle is not None, (corridor, ox, oy, reason)
        c = next(c for c in raw['navigation']['corridors'] if c['id'] == corridor)
        width = c['size'][0]
        free = (width-len(spots)*size['length'])/(len(spots)+1)
        assert free < min_free, (corridor, free)


def test_server_logs_never_contain_tokens_from_websocket_urls():
    """Regression (acceptance C, 2026-12-07): the render worker passes the service token as ``?token=`` (browsers
    cannot set WebSocket headers) and uvicorn logged the full URL of every accepted WebSocket."""
    import logging
    import uvicorn
    from digital_twin_gateway.ops.logging_setup import redact_server_logs
    redact_server_logs()
    uvicorn.Config(lambda scope: None)               # uvicorn's dictConfig runs after the app installs the filter
    seen = []

    class Keep(logging.Handler):
        def emit(self, record):
            seen.append(record.getMessage())
    keep = Keep()
    for name in ('uvicorn.error', 'uvicorn.access'):
        logging.getLogger(name).addHandler(keep)
    try:
        logging.getLogger('uvicorn.error').info('%s - "WebSocket %s" [accepted]', '127.0.0.1:5', '/ws/v1/world?protocol_version=1.0&token=s3cr3t-value')
        logging.getLogger('uvicorn.access').info('%s - "%s %s HTTP/%s" %d', '127.0.0.1:5', 'GET', '/api/v1/x?Token=abc&y=1', '1.1', 200)
    finally:
        for name in ('uvicorn.error', 'uvicorn.access'):
            logging.getLogger(name).removeHandler(keep)
    assert seen and not any('s3cr3t' in m or 'abc&' in m for m in seen), seen
    assert 'token=[redacted]' in seen[0] and 'protocol_version=1.0' in seen[0] and 'y=1' in seen[1]


def test_abc_blockage_variants_reach_a_camera_visible_corridor_and_fail_without_their_obstacle():
    """Regression (scenario batch, 2026-12-07): the A/B/C definition drove amr_01 to charger_02 first; from there the
    route to pick_south_e1 never entered a corridor cam_06 sees, the obstacle step logged ``placed: false`` and B
    passed without its fault. The run now starts at the spawn pose, and B/C fail when nothing was placed."""
    import json
    from pathlib import Path
    pytest.importorskip('amr_route_planner')
    from amr_route_planner import campus_graph as cg
    from amr_route_planner.campus_router import CampusRouter
    from digital_twin_gateway.ops import scenario_defs
    from digital_twin_gateway.ops.scenario_runner import CHECKS, corridor_at, route_points_ahead, visible_points
    raw = json.loads((Path(__file__).resolve().parents[2]/'atlas_scene/config/atlas_campus.scene.json').read_text())
    for variant in ('B', 'C'):
        d = scenario_defs.resolve('abc_corridor_blockage', variant)
        assert 'obstacles_placed' in d['checks'] and not d['setup']
        step = next(s for s in d['steps'] if s['action'] == 'obstacle')
        spawn = next(s for s in raw['spawns'] if s['robot_id'] == 'amr_01' and s['active'])
        artifact = json.loads(Path(cg.default_paths()['output']).read_text())
        t = artifact['registration']['transform']
        start = (spawn['pose'][0], spawn['pose'][1], spawn['pose'][5])
        route = CampusRouter(artifact, (t['x'], t['y'], t['yaw'])).plan(start, d['parameters']['destination'])
        ahead = route_points_ahead({'route': {'path': [list(p) for p in route.path]}}, {'x': start[0], 'y': start[1]})
        inside = [(x, y) for x, y, _ in ahead if corridor_at(raw, x, y)]
        assert any(visible_points(raw, step['camera'], inside)), variant

    class Run:
        placed = []
    assert not CHECKS['obstacles_placed'](Run, {}, {})['passed']
    Run.placed = [{'request': {}, 'accepted': True, 'reason': None}]
    assert CHECKS['obstacles_placed'](Run, {}, {})['passed']


def test_scenario_gateway_accepts_its_own_perception_worker_origin(monkeypatch):
    """Regression (scenario batch, 2026-12-07): the scenario perception service serves its render worker page from
    port+100 (8110), but the scenario Gateway only accepted the live service's origin (8100); the worker's WebSocket
    was refused and every scenario with perception aborted with 'perception service not ready'."""
    from digital_twin_gateway.ops.scenario_runner import scenario_origins
    monkeypatch.delenv('TWIN_ALLOWED_ORIGINS', raising=False)
    origins = scenario_origins(8110)
    assert 'http://127.0.0.1:8110' in origins and set(Settings.model_fields['allowed_origins'].default) <= set(origins)
    monkeypatch.setenv('TWIN_ALLOWED_ORIGINS', '["http://127.0.0.1:5173", "http://127.0.0.1:8110"]')
    assert scenario_origins(8110) == ['http://127.0.0.1:5173', 'http://127.0.0.1:8110']
    Settings(allowed_origins=tuple(origins))          # passes the Gateway's own origin validation


def test_aisle_blockade_physically_closes_the_rack_aisle_and_leaves_an_alternative_route():
    """F12.13: the open-hall A/B/C blockade (spine_west) is passable beside the lane; abc_aisle_blockage must block a
    rack aisle physically (gap narrower than the robot), be seen by its camera, sit ahead of the start station on
    the planned route, and leave the mission an alternative route once the lane closes."""
    import json, math
    from pathlib import Path
    pytest.importorskip('amr_route_planner')
    pytest.importorskip('amr_lite_sim')
    from atlas_scene.scene import Scene
    from amr_lite_sim import robot_model
    from amr_lite_sim.geometry import StaticIndex, oriented_box
    from amr_lite_sim.world import World
    from amr_route_planner import campus_graph as cg
    from amr_route_planner.campus_router import CampusRouter, blocked_connections
    from digital_twin_gateway.ops import scenario_defs
    from digital_twin_gateway.ops.scenario_runner import blockade, corridor_at, route_points_ahead, visible_points
    path = Path(__file__).resolve().parents[2]/'atlas_scene/config/atlas_campus.scene.json'
    raw, scene = json.loads(path.read_text()), Scene.load(path)
    artifact = json.loads(Path(cg.default_paths()['output']).read_text())
    t = artifact['registration']['transform']
    router = CampusRouter(artifact, (t['x'], t['y'], t['yaw']))
    half_width = artifact['sources']['footprint']['half_width']
    for variant in ('B', 'C'):
        d = scenario_defs.resolve('abc_aisle_blockage', variant)
        step = next(s for s in d['steps'] if s['action'] == 'obstacle')
        start_station = d['setup'][0]['destination']
        start = next(n for n in artifact['nodes'] if n['id'] == start_station)
        pose = (*start['position'], start['yaw'])
        route = router.plan(pose, d['parameters']['destination'])
        ahead = route_points_ahead({'route': {'path': [list(p) for p in route.path]}}, {'x': pose[0], 'y': pose[1]}, 0., 70.)
        assert min(math.hypot(x-step['x'], y-step['y']) for x, y, _ in ahead) < .3      # on the planned route
        assert math.dist(pose[:2], (step['x'], step['y'])) >= 8.
        assert visible_points(raw, step['camera'], [(step['x'], step['y'])]) == [True]
        size = raw['obstacle_catalogue'][step['kind']]
        spots = blockade(raw, step['x'], step['y'], step['yaw'], size, step['count'])
        world = World(scene, robot_model.load(), 'empty', robots=['amr_01'])
        polygons = []
        for ox, oy, yaw in spots:
            obstacle, reason = world.add_obstacle(step['kind'], ox, oy, yaw)
            assert obstacle is not None, reason
            polygons.append((f'o{len(polygons)}', oriented_box(ox, oy, yaw, size['length'], size['width'])))
        # physically closed: walk across the aisle at the blockade; no free run as wide as the robot
        static = StaticIndex(scene.band_polygons(0.035, 0.505))
        assert corridor_at(raw, step['x'], step['y'])['id'].startswith('aisle_')
        free, best = 0., 0.
        for k in range(-300, 301):
            x = step['x']+k*.01
            hit = static.circle_collides(x, step['y'], .005) or any(
                abs(x-ox) <= size['length']/2 and abs(step['y']-oy) <= size['width']/2 for ox, oy, _ in spots)
            free = 0. if hit else free+.01
            best = max(best, free)
        assert best < 2*half_width, best
        closed = blocked_connections(router.lanes(), polygons, 1.08)
        assert closed and set(closed) & set(route.connections)
        alternative = router.plan(pose, d['parameters']['destination'], blocked_connections=tuple(closed))
        assert not set(closed) & set(alternative.connections)


def test_scenario_alerts_are_isolated_from_live_and_from_other_runs(tmp_path):
    """Regression (scenario batch, 2026-12-07): alert dedup keys were global. A scenario run merged its new
    occurrence into the still-open alert of an earlier, dead run (no alert of its own), and the live Gateway loaded
    every open scenario alert after a restart and listed it as live."""
    from digital_twin_gateway.ops.alerts import close_scenario_alerts
    db = make_db(tmp_path)
    db.start()
    try:
        with db.transaction() as s:
            s.add(schema.TwinSession(id='live-1', kind='live', started_at=datetime.now(timezone.utc)))
            s.add(schema.TwinSession(id='scn-1', kind='scenario', started_at=datetime.now(timezone.utc), scenario_run_id='run-1'))
            s.add(schema.TwinSession(id='scn-2', kind='scenario', started_at=datetime.now(timezone.utc), scenario_run_id='run-2'))
        settings = OpsSettings(alert_suppress_s=0)
        live = AlertManager(settings, db, session_id='live-1')
        first = AlertManager(settings, db, session_id='scn-1', scope='run-1')
        live_alert = live.raise_alert('corridor_blocked', 'aisle#02', 'live')
        run1_alert = first.raise_alert('corridor_blocked', 'aisle#02', 'run 1')
        assert live_alert['id'] != run1_alert['id'] and run1_alert['dedup_key'].startswith('run:run-1|')
        db.flush()
        second = AlertManager(settings, db, session_id='scn-2', scope='run-2')
        second.load_open()
        assert second.active() == []                                       # an isolated run starts with no alerts
        run2_alert = second.raise_alert('corridor_blocked', 'aisle#02', 'run 2')
        assert run2_alert['id'] not in (run1_alert['id'], live_alert['id']) and run2_alert['occurrences'] == 1
        db.flush()
        restarted = AlertManager(settings, db, session_id='live-2')
        restarted.load_open()                                              # live restart: live alerts only
        assert [a['id'] for a in restarted.active()] == [live_alert['id']]
        with db.read() as s:
            states = {a.id: a.status for a in s.scalars(select(schema.Alert))}
        assert states[run1_alert['id']] == 'RESOLVED' and states[run2_alert['id']] == 'RESOLVED'
        assert states[live_alert['id']] == 'OPEN'
        assert close_scenario_alerts(db, 'run-2') == 0
    finally:
        db.stop()


def test_camera_settings_are_validated_versioned_audited_and_pushed_to_perception(app, monkeypatch):
    """Phase 15: per-camera perception settings live in the operational database (survive restarts), are changed by
    ADMIN only with optimistic versioning, recorded in the configuration history and pushed to the perception
    service. A perception service that is down does not lose the change (it is re-read by its catalogue sync)."""
    from digital_twin_gateway.ops import api as ops_api
    calls = []

    def fake_call(request, method, path, body=None, timeout=10):
        calls.append((method, path, body))
        if len(calls) > 1:
            from fastapi import HTTPException
            raise HTTPException(503, 'perception service unavailable: refused')
        return {'id': 'fixed:cam_02', 'inference_enabled': body['settings'].get('inference_enabled')}
    monkeypatch.setattr(ops_api, 'perception_call', fake_call)
    with TestClient(app) as client:
        login(client, 'admin')
        rows = {r['id']: r for r in client.get('/api/v1/config/sources').json()}
        assert {f'fixed:cam_0{i}' for i in range(1, 9)} | {f'onboard:amr_0{i}' for i in range(1, 4)} <= set(rows)
        assert rows['onboard:amr_01']['label'] == 'AMR-01 · Câmera embarcada'
        cam = rows['fixed:cam_02']
        assert cam['settings'] == {}
        url = '/api/v1/config/sources/fixed:cam_02/settings'
        r = client.put(url, json={'version': cam['version'], 'settings': {'inference_enabled': True, 'inference_fps': 2}})
        assert r.status_code == 200, r.text
        body = r.json()
        assert body['settings'] == {'inference_enabled': True, 'inference_fps': 2.0} and body['version'] == cam['version']+1
        assert body['perception']['applied'] and calls[0][1] == '/api/v1/perception/sources/fixed:cam_02/settings'
        assert calls[0][2] == {'settings': body['settings'], 'version': body['version'], 'active': True}
        stale = client.put(url, json={'version': cam['version'], 'settings': {'inference_fps': 3}})
        assert stale.status_code == 409
        for bad in ({'inference_fps': 0}, {'preview_quality': 'ultra'}, {'image_size': 700}, {'colour': 1}, {'occupancy': 'yes'}):
            assert client.put(url, json={'version': body['version'], 'settings': bad}).status_code == 422, bad
        # null resets a key to the profile default; the perception service is down: stored anyway, reported
        r = client.put(url, json={'version': body['version'], 'settings': {'inference_fps': None}})
        assert r.status_code == 200 and r.json()['settings'] == {'inference_enabled': True}
        assert r.json()['perception']['applied'] is False and 'unavailable' in r.json()['perception']['error']
        history = client.get('/api/v1/config/history/fixed:cam_02').json()
        assert [h['target_type'] for h in history[:2]] == ['source_settings', 'source_settings']
        assert history[1]['change']['inference_fps'] == {'from': None, 'to': 2.0}
        for user in ('operador', 'visualizador'):
            other = TestClient(app)
            login(other, user)
            assert other.put(url, json={'version': r.json()['version'], 'settings': {'inference_enabled': False}}).status_code == 403
            assert other.get('/api/v1/config/sources').json()                                 # still readable


def test_silent_camera_never_frees_its_zones():
    """Phase 15 (camera failure, source disabled, inference switched off): the source stops sending batches at all.
    A FREE zone becomes STALE once its observations expire (never declared free on old evidence); a confirmed visual
    blockage stays BLOCKED (the graph restriction holds) until the unconfirmed-restriction expiry, then expires to
    STALE with an occupancy_expired event, never to FREE."""
    cfg = OccupancyConfig()
    m = OccupancyManager([Z('aisle', 0, -1, 10, 1), Z('free', 20, -1, 30, 1)], cfg)
    t, seq = 0., 0
    while t <= cfg.blockage_confirm_s+cfg.clearance_confirm_s+2:
        b = batch(t, seq, [('pallet', 5, 0)])
        b['coverage']['free'] = 1.
        m.ingest(b)
        m.evaluate(t)
        t, seq = t+.25, seq+1
    assert m.status['aisle'].state == 'BLOCKED' and m.status['free'].state == 'FREE'
    last = t-.25
    m.evaluate(last+cfg.observation_expiry_s+.5)                      # camera silent
    assert m.status['free'].state == 'STALE' and m.status['aisle'].state == 'BLOCKED'
    assert m.virtual_obstacles()
    m.evaluate(last+cfg.restriction_expiry_s-1)
    assert m.status['aisle'].state == 'BLOCKED'
    m.evaluate(last+cfg.restriction_expiry_s+1)
    assert m.status['aisle'].state == 'STALE' and not m.virtual_obstacles() and m.expired == 1
