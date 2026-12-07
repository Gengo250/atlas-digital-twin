"""Phase 9 perception pieces without a browser or a trained model: calibration (simulated and the OpenCV tool on
synthetic checkerboards), projection with rejection reasons, ByteTrack wrapper, sources, coverage."""
import json
import math
import sys
import threading
import time
from pathlib import Path
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'scripts'))
from atlas_vision.calibration import (Calibration, CalibrationStore, CameraModel, Extrinsics, Intrinsics,  # noqa: E402
                                      calibration_for_fixed, fixed_from_scene, model_difference_px)
from atlas_vision.paths import SCENE  # noqa: E402
from atlas_vision.projection import ProjectionConfig, project  # noqa: E402

CAMERAS = {c['id']: c for c in json.loads(Path(SCENE).read_text())['cameras']}


def cam06(width=1280, height=720):
    return fixed_from_scene(CAMERAS['cam_06'], width, height)


# ------------------------------------------------------------------ calibration
def test_fixed_camera_projection_round_trip_on_the_floor():
    model = cam06()
    floor = np.array([[2., 10., 0.], [0., 5., 0.], [6., 12., 0.]])
    pix, depth = model.project(floor)
    assert (depth > 0).all()
    back, valid = model.ground_points(pix)
    assert valid.all() and np.allclose(back, floor[:, :2], atol=1e-6)
    H = model.homography()
    back_h = model.ground_from_homography(pix)
    assert np.allclose(back_h, floor[:, :2], atol=1e-6) and H.shape == (3, 3)


def test_calibration_record_versioning_and_store(tmp_path):
    cal = calibration_for_fixed(CAMERAS['cam_06'], 1280, 720)
    store = CalibrationStore(tmp_path)
    v1 = store.save(cal)
    assert store.load('cam_06').version == v1 and v1 == cal.content_hash()
    moved = dict(CAMERAS['cam_06'], position=[2, 22.5, 10.5])
    v2 = store.save(calibration_for_fixed(moved, 1280, 720))
    assert v2 != v1 and store.load('cam_06').version == v2 and sorted(store.versions('cam_06')) == sorted([v1, v2])
    diff = model_difference_px(store.load('cam_06', v1).model(), store.load('cam_06').model(),
                               np.array([[2., 10., 0.], [0., 5., 0.]]))
    assert diff > 1.                                       # a 0.5 m camera move is visible in pixels


def synthetic_views(model_K, dist, cols, rows, square, n=18, noise=.15, seed=3):
    import cv2
    from calibrate_camera import board_points
    rng = np.random.default_rng(seed)
    obj = board_points(cols, rows, square)
    views = []
    for i in range(n):
        rvec = rng.normal(0, .35, 3)
        tvec = np.array([rng.uniform(-.15, .05), rng.uniform(-.1, .05), rng.uniform(.5, .9)])
        pix, _ = cv2.projectPoints(obj, rvec, tvec, model_K, dist)
        pix = pix.reshape(-1, 2)+rng.normal(0, noise, (len(obj), 2))
        if (pix < 0).any() or (pix[:, 0] > 1280).any() or (pix[:, 1] > 720).any():
            continue
        views.append((f'v{i}', pix.reshape(-1, 1, 2).astype(np.float32)))
    return views


def test_checkerboard_intrinsics_recovered_from_synthetic_views():
    from calibrate_camera import calibrate_views
    K = np.array([[900., 0, 640], [0, 905., 360], [0, 0, 1]])
    dist = np.array([-.12, .05, 0., 0., 0.])
    views = synthetic_views(K, dist, 9, 6, .03)
    assert len(views) >= 8
    report = calibrate_views(views, (1280, 720), 9, 6, .03, max_view_error=1.5)
    assert report['rms_px'] < .5
    assert report['fx'] == pytest.approx(900, rel=.02) and report['fy'] == pytest.approx(905, rel=.02)
    assert report['cx'] == pytest.approx(640, abs=8) and report['distortion'][0] == pytest.approx(-.12, abs=.04)


def test_floor_pose_from_surveyed_points_matches_the_true_camera():
    from calibrate_camera import solve_pose
    truth = cam06()
    intr = {'fx': truth.intrinsics.fx, 'fy': truth.intrinsics.fy, 'cx': truth.intrinsics.cx, 'cy': truth.intrinsics.cy,
            'width': 1280, 'height': 720, 'distortion': [0.]*5}
    world = np.array([[x, y, 0.] for x in (-4., 0., 4., 8.) for y in (6., 10., 14.)])
    pix, _ = truth.project(world)
    pix = pix+np.random.default_rng(1).normal(0, .3, pix.shape)
    rotation, position, err = solve_pose(intr, world, pix)
    assert np.allclose(position, truth.t, atol=.1) and np.allclose(rotation, truth.R, atol=.01)
    assert float(np.sqrt(np.mean(err**2))) < 1.


def test_extrinsics_cli_refuses_a_poor_survey(tmp_path, monkeypatch):
    import calibrate_camera
    truth = cam06()
    intr = {'fx': truth.intrinsics.fx, 'fy': truth.intrinsics.fy, 'cx': truth.intrinsics.cx, 'cy': truth.intrinsics.cy,
            'width': 1280, 'height': 720, 'distortion': [0.]*5, 'rms_px': .4, 'views': ['a']}
    (tmp_path/'intr.json').write_text(json.dumps(intr))
    world = np.array([[x, y, 0.] for x in (-4., 4.) for y in (6., 14.)]+[[0., 10., 0.]])     # 5 points only
    pix, _ = truth.project(world)
    with open(tmp_path/'survey.csv', 'w') as f:
        f.write('x,y,z,u,v\n'+''.join(f'{p[0]},{p[1]},0,{q[0]},{q[1]}\n' for p, q in zip(world, pix)))
    monkeypatch.setattr(sys, 'argv', ['calibrate_camera.py', 'extrinsics', '--source-id', 'usb:0', '--intrinsics',
                                      str(tmp_path/'intr.json'), '--points', str(tmp_path/'survey.csv'), '--store', str(tmp_path/'cal')])
    with pytest.raises(SystemExit, match='NOT accepted'):
        calibrate_camera.main()
    store = CalibrationStore(tmp_path/'cal')
    assert store.load('usb:0') is None                       # an unaccepted record is not activated
    (record,) = store.versions('usb:0')
    saved = store.load('usb:0', record)
    assert not saved.valid and '< 6' in saved.validity_reason and saved.method == 'opencv_checkerboard'


# ------------------------------------------------------------------ projection
def test_projection_rejection_reasons_and_uncertainty_growth():
    model = cam06()
    cfg = ProjectionConfig(max_range_m=35, max_sigma_m=1.5)
    near_px, _ = model.project(np.array([[2., 10., 0.]]))
    far_px, _ = model.project(np.array([[2., -8., 0.]]))
    u, v = near_px[0]
    fu, fv = far_px[0]
    dets = [{'bbox_xyxy': (u-40, v-60, u+40, v), 'label': 'pallet'},
            {'bbox_xyxy': (fu-10, fv-15, fu+10, fv), 'label': 'pallet'},
            {'bbox_xyxy': (100, 600, 200, 719), 'label': 'box'},              # touches the bottom border
            {'bbox_xyxy': (600, 10, 640, 40), 'label': 'box'}]                # above the horizon / far
    out = project(model, dets, cfg)
    (near, r0), (far, r1), (_, r2), (_, r3) = out
    assert r0 is None and math.hypot(near.contact[0]-2, near.contact[1]-10) < .05
    assert r2 == 'truncated' and r3 in ('no_ground', 'out_of_range', 'uncertain')
    if far is not None:
        assert far.sigma_m > near.sigma_m
    assert project(None, dets, cfg) == [(None, 'calibration_invalid')]*4
    hidden = [{'bbox_xyxy': (u-40, v-60, u+40, v-30), 'label': 'box'}, {'bbox_xyxy': (u-60, v-80, u+60, v), 'label': 'pallet'}]
    assert project(model, hidden, cfg)[0][1] == 'occluded'


# ------------------------------------------------------------------ tracking (ByteTrack)
def test_bytetrack_keeps_identity_and_refuses_out_of_order_frames():
    pytest.importorskip('ultralytics')
    from atlas_vision.tracking import SourceTracker
    tr = SourceTracker('fixed:cam_06', 's1', ['person', 'pallet'], fps=5)
    ids = []
    for k in range(6):
        det = [{'bbox_xyxy': (100+4*k, 100, 160+4*k, 220), 'confidence': .9, 'class_id': 0}]
        per, tracks = tr.update(det, 1.+.2*k)
        if per[0] is not None:
            ids.append(per[0].track_id)
    assert len(set(ids)) == 1 and ids[0].startswith('fixed:cam_06:s1:')
    assert tracks[0].state == 'confirmed' and tracks[0].class_name == 'person'
    assert tr.update([], 1.5) is None and tr.refused['out_of_order'] == 1
    per, tracks = tr.update([], 30.)                         # long gap: identities are not carried over
    assert tracks == []


def test_track_velocity_from_world_positions():
    from atlas_vision.tracking import Track, TrackerConfig
    t = Track('a', 's')
    for k in range(6):
        t.world.append((k*.5, 1.+.5*k*.5, 2., .2))
    vx, vy = t.velocity(TrackerConfig())
    assert vx == pytest.approx(.5) and vy == pytest.approx(0, abs=1e-9)


# ------------------------------------------------------------------ sources
class FakeCap:
    def __init__(self, frames, fail_after=None):
        self.frames, self.n, self.fail_after = frames, 0, fail_after

    def read(self):
        if self.fail_after is not None and self.n >= self.fail_after:
            return False, None
        self.n += 1
        time.sleep(.01)
        return True, np.full((48, 64, 3), self.n % 255, np.uint8)

    def get(self, prop):
        return 0

    def set(self, *a):
        pass

    def release(self):
        pass


def test_opencv_source_newest_frame_reconnect_and_redaction():
    from atlas_vision.sources import OpenCVSource, SourceSpec, load_specs
    opens = []

    def opener():
        opens.append(1)
        if len(opens) == 1:
            raise IOError('connection refused')
        return FakeCap(None, fail_after=20 if len(opens) == 2 else None)

    spec = SourceSpec.parse({'id': 'rtsp:dock', 'kind': 'rtsp', 'url': 'rtsp://user:secret@10.0.0.5:554/stream'})
    assert 'secret' not in json.dumps(spec.public()) and spec.public()['url'] == 'rtsp://10.0.0.5:554/stream'
    src = OpenCVSource(spec, max_age_s=1., opener=opener)
    src.start()
    try:
        deadline = time.time()+8
        frames = []
        while time.time() < deadline and len(opens) < 3:
            f = src.read(timeout=.5)
            if f is not None:
                frames.append(f.seq)
        assert len(opens) >= 3                                 # refused, interrupted, reopened
        assert src.status.reconnects >= 2 and frames == sorted(frames) and len(set(frames)) == len(frames)
    finally:
        src.close()
    with pytest.raises(ValueError):
        SourceSpec.parse({'id': 'x', 'kind': 'rtsp'})          # needs url
    with pytest.raises(ValueError):
        load_specs([{'id': 'a', 'kind': 'usb', 'device': 0}, {'id': 'a', 'kind': 'usb', 'device': 1}])


def test_opencv_source_refuses_stale_frames():
    from atlas_vision.sources import OpenCVSource, SourceSpec
    src = OpenCVSource(SourceSpec.parse({'id': 'usb:0', 'kind': 'usb', 'device': 0}), max_age_s=.05, opener=lambda: FakeCap(None))
    from atlas_vision.sources import SourceFrame
    src.latest = SourceFrame('usb:0', np.zeros((2, 2, 3), np.uint8), 0., 'wall', 1, time.time()-1.)
    assert src.read(timeout=.1) is None and src.status.stale == 1


# ------------------------------------------------------------------ coverage
def test_fixed_camera_coverage_is_line_of_sight_limited():
    from atlas_vision.coverage import CoverageModel
    cov = CoverageModel()
    seen = cov.fixed('fixed:cam_06', 'v1', cam06(), 35.)
    assert seen and all(0 < f <= 1 for f in seen.values())
    assert cov.fixed('fixed:cam_06', 'v1', cam06(), 35.) is seen      # cached per calibration version
    far = [z.id for z in cov.zones if math.hypot(z.centre[0]-2, z.centre[1]-22.5) > 60]
    assert far and not any(z in seen for z in far)


def test_injected_source_fault_behaves_as_a_disconnected_camera():
    """fail/restore (fault injection): no frames and status offline with the injected error; restore recovers.
    A disabled source (operator action) is reported as disabled, not as a failure."""
    import asyncio
    from atlas_vision.sources import RenderedSource, SourceSpec

    class Channel:
        connected = True

        async def request(self, job, timeout, priority=1):
            class F:
                rgb, sim_time, header = np.zeros((2, 2, 3), np.uint8), 1., {}
            return F()
    src = RenderedSource(SourceSpec.parse({'id': 'fixed:cam_06', 'kind': 'sim_fixed', 'camera_id': 'cam_06'}), Channel(), 4, 4)
    assert asyncio.run(src.read()) is not None and src.status.snapshot()['status'] == 'online'
    src.fault = 'camera disconnected'
    assert asyncio.run(src.read()) is None
    snap = src.status.snapshot()
    assert snap['status'] == 'offline' and 'injected fault' in snap['last_error']
    src.fault = None
    assert asyncio.run(src.read()) is not None and src.status.snapshot()['status'] == 'online'
    src.spec.enabled = False
    assert asyncio.run(src.read()) is None and src.status.snapshot()['status'] == 'disabled'


def test_rendered_source_is_connecting_not_offline_until_its_worker_first_connects():
    """Regression (scenario batch, 2026-12-07): each perception start reported the source offline for the ~2 s the
    render worker took to connect, raising a camera_disconnected alert. Before the first frame and within the
    startup grace the source is 'connecting'; after the grace, or after frames have flowed, it is an outage."""
    import asyncio
    from atlas_vision.sources import RenderedSource, SourceSpec

    class Channel:
        connected = False

        async def request(self, job, timeout, priority=1):
            class F:
                rgb, sim_time, header = np.zeros((2, 2, 3), np.uint8), 1., {}
            return F()
    channel = Channel()
    src = RenderedSource(SourceSpec.parse({'id': 'fixed:cam_06', 'kind': 'sim_fixed', 'camera_id': 'cam_06'}), channel, 4, 4)
    assert asyncio.run(src.read()) is None and src.status.snapshot()['status'] == 'connecting'
    channel.connected = True
    assert asyncio.run(src.read()) is not None and src.status.snapshot()['status'] == 'online'
    channel.connected = False                                            # worker lost after frames: an outage
    assert asyncio.run(src.read()) is None and src.status.snapshot()['status'] == 'offline'
    late = RenderedSource(SourceSpec.parse({'id': 'fixed:cam_02', 'kind': 'sim_fixed', 'camera_id': 'cam_02'}), Channel(), 4, 4)
    late.created -= late.STARTUP_GRACE_S+1                               # never connected within the grace
    assert asyncio.run(late.read()) is None and late.status.snapshot()['status'] == 'offline'


def test_fault_injection_endpoint_is_refused_outside_development(monkeypatch):
    import serve_perception
    monkeypatch.delenv('ATLAS_ENVIRONMENT', raising=False)
    monkeypatch.delenv('TWIN_SESSION_KIND', raising=False)
    assert not serve_perception.fault_injection_allowed()
    monkeypatch.setenv('TWIN_SESSION_KIND', 'scenario')
    assert serve_perception.fault_injection_allowed()
    monkeypatch.delenv('TWIN_SESSION_KIND')
    monkeypatch.setenv('ATLAS_ENVIRONMENT', 'production')
    assert not serve_perception.fault_injection_allowed()


def test_tracker_restarts_with_a_new_simulation_session():
    """Regression (acceptance C, 2026-12-07): after a runtime restart the simulation clock restarted at zero and the
    source trackers refused every frame as out of order, so the perception service published nothing while its
    sources looked online. A new engine session now starts a new tracker (ids suffixed, no collision)."""
    from types import SimpleNamespace
    from atlas_vision.perception import Perception, SourceStats
    p = Perception.__new__(Perception)
    p.trackers, p.tracker_engine, p.session = {}, {}, '034541'
    p.detector = SimpleNamespace(names=['person', 'forklift', 'amr', 'pallet', 'box', 'cone'])
    spec, stats = SimpleNamespace(fps=5), SourceStats()
    det = [{'bbox_xyxy': [100, 100, 160, 220], 'confidence': .9, 'class_id': 0}]
    t = p.tracker_for('fixed:cam_06', spec, 'engine-a', stats)
    for k in range(5):
        assert t.update(det, 1000.+k*.2) is not None
    assert t.update(det, 3.) is None                                   # same session: an old stamp is refused
    t2 = p.tracker_for('fixed:cam_06', spec, 'engine-b', stats)        # new simulation session: new tracker
    assert t2 is not t and stats.tracker_resets == 1 and t2.session == '034541.1'
    result = None
    for k in range(5):
        result = t2.update(det, 3.+k*.2)
        assert result is not None
    assert any(tr is not None and tr.track_id.startswith('fixed:cam_06:034541.1:') for tr in result[0])
    assert p.tracker_for('fixed:cam_06', spec, 'engine-b', stats) is t2 and stats.tracker_resets == 1
    assert p.tracker_for('usb:0', spec, None, stats) is p.tracker_for('usb:0', spec, None, stats)   # physical: no session


def test_render_gate_serves_fixed_cameras_first_and_survives_cancelled_waiters():
    """P13.5: one capture at a time on the single render worker; a fixed camera (priority 0) waiting at the same time
    as onboard cameras (priority 1) is served first, arrival order within a priority, and a cancelled waiter neither
    blocks the gate nor loses a grant."""
    import asyncio
    from atlas_vision.render_worker import PriorityGate

    async def scenario():
        gate, served = PriorityGate(), []
        await gate.acquire(1)                                   # an onboard capture in progress

        async def capture(name, priority):
            await gate.acquire(priority)
            served.append(name)
            await asyncio.sleep(0)
            gate.release()
        tasks = [asyncio.create_task(capture(n, p)) for n, p in (('onboard_a', 1), ('onboard_b', 1), ('fixed', 0))]
        doomed = asyncio.create_task(capture('cancelled', 0))
        await asyncio.sleep(0)
        doomed.cancel()
        gate.release()
        await asyncio.gather(*tasks)
        assert served == ['fixed', 'onboard_a', 'onboard_b']
        assert not gate.busy and not [w for w in gate.waiters if not w[2].done()]
        # A waiter granted the gate while it is being cancelled hands it on.
        await gate.acquire(1)
        waiter = asyncio.create_task(gate.acquire(0))
        nxt = asyncio.create_task(capture('next', 1))
        await asyncio.sleep(0)
        gate.release()                                          # grants `waiter` ...
        waiter.cancel()                                         # ... which is cancelled before it runs
        await asyncio.wait_for(nxt, 1.)
        assert served[-1] == 'next' and not gate.busy
    asyncio.run(scenario())


def test_fixed_cadence_makes_up_overruns_without_bursts():
    """P13.5: a 5 FPS source whose frames take 150 ms with every third one at 260 ms keeps 5 FPS on the fixed cadence
    (sleeping period - elapsed gave one slot per overrun away); after a long stall it restarts instead of bursting."""
    from atlas_vision.perception import next_frame_start
    period, now, deadline, starts = .2, 0., None, []
    for i in range(30):
        started = now
        starts.append(started)
        now += .26 if i % 3 == 2 else .15
        deadline = next_frame_start(deadline, started, period, now)
        now = max(now, deadline)
    rate = (len(starts)-1)/(starts[-1]-starts[0])
    assert 4.9 <= rate <= 5.0+1e-9
    assert min(b-a for a, b in zip(starts, starts[1:])) >= .15-1e-9   # never faster than the frame itself
    # A 2 s stall: the next slot restarts at the stall's end (no catch-up burst of ten frames).
    assert next_frame_start(10., 10., period, 12.5) == 12.5
    assert next_frame_start(10., 10., period, 10.25) == 10.2           # 50 ms late: made up by the next wait
