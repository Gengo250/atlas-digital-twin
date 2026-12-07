"""Phase 15 camera management without a browser or a trained model: catalogue registration (all 11 cameras,
independent of --sources and of startup order), dynamic discovery and reconciliation with the Gateway, state
machine (connection vs inference, Bug 03 regression), persisted settings and their precedence, the inference
scheduler (priorities, fairness, budget) and the render gate's aging."""
import asyncio
import sys
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'scripts'))
from atlas_vision import perception as perception_module  # noqa: E402
from atlas_vision.camera_control import (Demand, SettingsError, SourceSettings, allocate, load_profiles,  # noqa: E402
                                         preview_size, tier_of, validate)
from atlas_vision.sources import RenderedSource, SourceSpec  # noqa: E402

FIXED = [f'fixed:cam_0{i}' for i in range(1, 9)]
ONBOARD = [f'onboard:amr_0{i}' for i in range(1, 4)]
INFERENCE_YAML = yaml.safe_load((ROOT/'configs/inference.yaml').read_text())


class StubDetector:
    names = ['person', 'forklift', 'amr', 'pallet', 'box', 'cone']

    def __init__(self, *a, **k):
        self.loaded = False


def config():
    return {'model_path': 'none.pt', 'device': 'cpu', 'image_size': 640, 'confidence_threshold': .35, 'iou_threshold': .7,
            'max_frame_age_s': 1., 'capture': {'width': 640, 'height': 480}, 'gateway': 'http://127.0.0.1:9',
            'report_to_gateway': False, 'sources_file': str(ROOT/'configs/sources.yaml')}


@pytest.fixture
def make(monkeypatch):
    """A Perception service over the real catalogue, with a stub detector and no Gateway/ROS output."""
    import serve_perception
    monkeypatch.setattr(perception_module, 'Detector', StubDetector)
    profiles = load_profiles(INFERENCE_YAML['profiles'])

    def build(selection=None, robots='all', profile='standard'):
        cfg = config()
        if selection is None:
            specs, pinned = [s for s in serve_perception.load_catalogue(cfg)[0]], None
        else:
            specs, pinned = serve_perception.select_specs(cfg, selection, [])
        specs = serve_perception.restrict_robots(specs, robots)
        return perception_module.Perception(cfg, [s for s in specs if s.kind in ('sim_fixed', 'sim_onboard')],
                                            profile=profiles[profile], pinned=pinned), cfg
    return build


# ------------------------------------------------------------------ catalogue (Bugs 01, 04, 05)
def test_catalogue_registers_the_eleven_cameras_with_their_labels(make):
    p, _ = make()
    assert sorted(p.specs) == sorted(FIXED+ONBOARD)
    assert p.specs['fixed:cam_06'].label and p.specs['fixed:cam_06'].group == 'fixed'
    assert p.specs['onboard:amr_02'].label == 'AMR-02 · Câmera embarcada' and p.specs['onboard:amr_02'].group == 'onboard'
    assert all(p.source_public(s)['registered'] for s in p.specs)
    # Labels in Portuguese, one location per camera, no duplicate label
    labels = [p.specs[s].label for s in p.specs]
    assert len(set(labels)) == 11 and all(p.specs[s].location for s in p.specs)


@pytest.mark.parametrize('selection', ['fixed:cam_06', 'onboard', 'none', 'fixed:cam_01,onboard:amr_03'])
def test_sources_argument_pins_inference_but_never_registration(make, selection):
    """Bug 04: --sources used to decide which cameras existed. Now every camera is registered whatever it says; it
    only pins the inference set."""
    p, _ = make(selection)
    assert sorted(p.specs) == sorted(FIXED+ONBOARD)
    running = sorted(s for s, rt in p.runtime.items() if rt.settings.inference_enabled)
    wanted = {'fixed:cam_06': ['fixed:cam_06'], 'onboard': ONBOARD, 'none': [],
              'fixed:cam_01,onboard:amr_03': ['fixed:cam_01', 'onboard:amr_03']}[selection]
    assert running == sorted(wanted)
    assert all(p.runtime[s].settings_origin == 'cli' for s in p.specs)


def test_unknown_or_duplicate_sources_are_refused():
    import serve_perception
    with pytest.raises(SystemExit, match='unknown source'):
        serve_perception.select_specs(config(), 'fixed:cam_99', [])
    with pytest.raises(SystemExit, match='duplicate'):
        serve_perception.select_specs(config(), 'fixed:cam_06,fixed:cam_06', [])


def test_robots_filter_and_registration_is_idempotent(make):
    p, _ = make(robots='amr_01')
    assert sorted(s for s in p.specs if s.startswith('onboard')) == ['onboard:amr_01']
    import serve_perception
    assert p.add_source(serve_perception.onboard_spec('amr_01')) is False          # no duplicate
    assert p.add_source(serve_perception.onboard_spec('amr_02'), origin='discovered') is True
    assert p.runtime['onboard:amr_02'].origin == 'discovered' and len(p.specs) == 10


class FakeGateway:
    def __init__(self):
        self.up, self.robots, self.rows = False, [], []

    def fetch(self, path):
        if not self.up:
            raise ConnectionRefusedError('gateway down')
        if path == '/api/v1/world':
            return {'entities': [{'id': r, 'type': 'amr'} for r in self.robots]}
        if path == '/api/v1/config/sources':
            return self.rows
        raise AssertionError(path)


def catalogue_for(p, cfg, gateway, robots='all'):
    import serve_perception
    c = serve_perception.Catalogue(p, cfg, None, robots)
    c.fetch = gateway.fetch
    return c


@pytest.mark.parametrize('order', ['perception_first', 'runtime_first', 'together', 'gateway_restart'])
def test_startup_orders_converge_to_the_full_catalogue(make, order):
    """Bug 05: the onboard cameras of AMRs that appear after the service started are available as soon as the
    robots are in the world state; a Gateway that is down or restarts never removes a camera."""
    p, cfg = make()
    gw = FakeGateway()
    cat = catalogue_for(p, cfg, gw)

    async def scenario():
        if order == 'runtime_first':
            gw.up, gw.robots = True, ['amr_01', 'amr_02', 'amr_03']
        assert (await cat.sync_once()) is (order == 'runtime_first')
        if order != 'runtime_first':
            assert cat.state['gateway'] == 'unreachable'
            assert all(p.sources[s].present is None for s in ONBOARD)               # unknown, not unavailable
            gw.up = True                                                            # Gateway up, fleet initialising
            await cat.sync_once()
            assert all(p.sources[s].present is False for s in ONBOARD)
            gw.robots = ['amr_01']
            await cat.sync_once()
            assert p.sources['onboard:amr_01'].present and p.sources['onboard:amr_02'].present is False
            gw.robots = ['amr_01', 'amr_02', 'amr_03']
            await cat.sync_once()
        if order == 'gateway_restart':
            gw.up = False
            assert not await cat.sync_once()
            gw.up = True
            await cat.sync_once()
        assert sorted(p.specs) == sorted(FIXED+ONBOARD)
        assert all(p.sources[s].present for s in ONBOARD) and cat.state['gateway'] == 'online'
    asyncio.run(scenario())


def test_unavailable_onboard_camera_is_paused_not_failed(make):
    p, _ = make()
    p.set_presence([])
    p.reschedule()
    channel = type('C', (), {'connected': True})()
    src = p.sources['onboard:amr_01']
    src.channel = channel
    assert asyncio.run(src.read()) is None and src.snapshot()['status'] == 'unavailable'
    state, reason = p.inference_state('onboard:amr_01')
    assert state == 'paused' and 'world state' in reason
    assert p.allocation.get('onboard:amr_01', 0.) == 0.


def test_new_amr_discovered_and_gateway_sources_reconciled(make):
    p, cfg = make()
    gw = FakeGateway()
    gw.up, gw.robots = True, ['amr_01', 'amr_02', 'amr_03', 'amr_04']
    gw.rows = [{'id': 'fixed:cam_06', 'kind': 'sim_fixed', 'label': 'CAM-06 · Doca', 'version': 3, 'active': True,
                'settings': {'inference_fps': 4.0}},
               {'id': 'fixed:cam_09', 'kind': 'sim_fixed', 'label': 'CAM-09', 'version': 1, 'active': True,
                'config': {'camera_id': 'cam_09'}, 'settings': {}}]
    cat = catalogue_for(p, cfg, gw)
    asyncio.run(cat.sync_once())
    assert 'onboard:amr_04' in p.specs and cat.state['discovered'] == ['amr_04']
    assert 'fixed:cam_09' in p.specs and p.runtime['fixed:cam_09'].origin == 'gateway'
    assert p.specs['fixed:cam_06'].label == 'CAM-06 · Doca'
    assert p.runtime['fixed:cam_06'].settings.inference_fps == 4.0 and p.runtime['fixed:cam_06'].settings_origin == 'gateway'
    gw.rows = gw.rows[:1]                                       # the operator removed CAM-09
    asyncio.run(cat.sync_once())
    assert 'fixed:cam_09' not in p.specs and cat.state['retired'] == ['fixed:cam_09']
    assert 'fixed:cam_06' in p.specs                            # configured cameras are never retired


# ------------------------------------------------------------------ states (Bug 03)
class Channel:
    connected = True

    async def request(self, job, timeout, priority=1):
        class F:
            rgb, sim_time, header = np.zeros((2, 2, 3), np.uint8), 1., {}
        return F()


def test_disable_then_enable_returns_online_not_disabled():
    """Bug 03 regression: after disable → enable the stored state stayed 'disabled' while frames flowed."""
    src = RenderedSource(SourceSpec.parse({'id': 'fixed:cam_06', 'kind': 'sim_fixed', 'camera_id': 'cam_06'}), Channel(), 4, 4)
    assert src.snapshot()['status'] == 'registered'
    assert asyncio.run(src.read()) is not None and src.snapshot()['status'] == 'online'
    src.spec.enabled = False
    assert asyncio.run(src.read()) is None and src.snapshot()['status'] == 'disabled'
    src.spec.enabled = True
    assert asyncio.run(src.read()) is not None
    snap = src.snapshot()
    assert snap['status'] == 'online' and snap['last_error'] is None


def test_stale_frames_report_stale_and_no_fps():
    src = RenderedSource(SourceSpec.parse({'id': 'fixed:cam_06', 'kind': 'sim_fixed', 'camera_id': 'cam_06'}), Channel(), 4, 4)
    for _ in range(3):
        asyncio.run(src.read())
    src.status.last_frame_wall -= 30
    snap = src.snapshot()
    assert snap['status'] == 'stale' and snap['capture_fps'] == 0.


def test_inference_disabled_source_stays_viewable_and_consistent(make):
    """Connection and inference are independent: inference off → 'disabled' inference on an online camera, and the
    public record never says the camera is disabled."""
    p, _ = make()
    p.set_enabled('fixed:cam_06', False)
    pub = p.source_public('fixed:cam_06')
    assert pub['inference_enabled'] is False and pub['inference']['state'] == 'disabled'
    assert pub['connection_status'] != 'disabled' and pub['active'] is True
    assert p.mode_for('fixed:cam_06') == 'probe'
    p.runtime['fixed:cam_06'].viewers.add(perception_module.Viewer())
    assert p.mode_for('fixed:cam_06') == 'preview'                      # raw video without inference
    p.set_enabled('fixed:cam_06', True)
    assert p.source_public('fixed:cam_06')['inference']['state'] == 'starting'
    assert p.mode_for('fixed:cam_06') == 'inference'
    rt = p.runtime['fixed:cam_06']
    rt.last_inference = time.monotonic()
    assert p.inference_state('fixed:cam_06') == ('running', None)
    p.specs['fixed:cam_06'].enabled = False                             # source deactivated by an operator
    assert p.inference_state('fixed:cam_06')[0] == 'disabled' and p.mode_for('fixed:cam_06') == 'idle'


# ------------------------------------------------------------------ settings
@pytest.mark.parametrize('bad', [{'inference_fps': 0}, {'inference_fps': 16}, {'inference_fps': True}, {'preview_quality': 'ultra'},
                                 {'image_size': 700}, {'confidence_threshold': .99}, {'occupancy': 'yes'}, {'colour': 'red'}, []])
def test_settings_validation_refuses_bad_values(bad):
    with pytest.raises(SettingsError):
        validate(bad)


def test_settings_precedence_profile_persisted_runtime(make):
    p, _ = make()
    rt = p.runtime['fixed:cam_02']
    assert rt.settings.inference_enabled is False and rt.settings_origin == 'profile'      # standard: fixed off
    assert p.runtime['fixed:cam_06'].settings.inference_enabled and p.runtime['fixed:cam_06'].settings.inference_fps == 5
    assert p.apply_persisted('fixed:cam_02', {'inference_enabled': True, 'inference_fps': 2}, 1)
    assert rt.settings.inference_enabled and rt.settings.inference_fps == 2 and rt.settings_origin == 'gateway'
    assert not p.apply_persisted('fixed:cam_02', {'inference_enabled': True, 'inference_fps': 2}, 1)   # same version
    p.set_override('fixed:cam_02', {'inference_fps': 1})
    assert rt.settings.inference_fps == 1 and rt.settings_origin == 'runtime'
    p.apply_persisted('fixed:cam_02', {'inference_enabled': False}, 2)                 # a stored change supersedes
    assert rt.override == {} and not rt.settings.inference_enabled
    p.apply_persisted('fixed:cam_02', {'inference_fps': 99}, 3)                        # invalid stored settings
    assert rt.settings_error and rt.settings.inference_fps == 3 and p.source_public('fixed:cam_02')['settings_error']


def test_profiles_load_and_differ():
    profiles = load_profiles(INFERENCE_YAML['profiles'])
    assert set(profiles) == {'low', 'standard', 'full'}
    low, std, full = profiles['low'], profiles['standard'], profiles['full']
    assert low.max_inference_fps < std.max_inference_fps < full.max_inference_fps
    assert not low.settings_for('onboard:amr_01', 'sim_onboard').inference_enabled
    assert std.settings_for('onboard:amr_01', 'sim_onboard').inference_enabled
    assert full.settings_for('fixed:cam_02', 'sim_fixed').inference_enabled
    assert std.settings_for('fixed:cam_06', 'sim_fixed').inference_fps == 5


def test_preview_size_never_exceeds_the_capture():
    assert preview_size('sim_fixed', 'low', (1280, 720)) == (640, 360)
    assert preview_size('sim_fixed', 'high', (1280, 720)) == (1280, 720)
    assert preview_size('sim_onboard', 'auto', (640, 480)) == (640, 480)


# ------------------------------------------------------------------ scheduler
def test_allocation_unlimited_gives_every_target():
    d = [Demand('a', 5, 0), Demand('b', 3, 2)]
    assert allocate(d, None) == {'a': 5, 'b': 3}


def test_allocation_serves_operational_tier_first_and_is_fair_inside_a_tier():
    d = [Demand('cam_06', 5, 0), Demand('amr_01', 3, 0), Demand('amr_02', 3, 0), Demand('amr_03', 3, 0),
         Demand('cam_02', 3, 1), Demand('cam_03', 3, 2)]
    a = allocate(d, 16)
    assert a['cam_06'] == 5 and a['amr_01'] == a['amr_02'] == a['amr_03'] == 3      # 14 to operational
    assert a['cam_02'] == 2 and a['cam_03'] == 0                                    # viewed before background
    a = allocate(d, 10)
    assert a['amr_01'] == a['amr_02'] == a['amr_03'] == 2.5 and a['cam_06'] == 2.5   # water-filling: equal shares
    assert a['cam_02'] == a['cam_03'] == 0
    assert sum(allocate(d, 7.3).values()) <= 7.3 + 1e-6


def test_allocation_pauses_rather_than_starving():
    d = [Demand(f's{i}', 3, 0) for i in range(5)]
    a = allocate(d, 1.2, min_fps=.5)
    assert sorted(a.values()) == [0, 0, 0, .5, .5] and a['s0'] == a['s1'] == .5


def test_tiers():
    s = SourceSettings(inference_enabled=True, occupancy=True)
    assert tier_of(s, 0, 0) == 0
    assert tier_of(SourceSettings(inference_enabled=True), 0, 1) == 1
    assert tier_of(SourceSettings(), 1, 1) == 1                      # on-demand detection of a viewer
    assert tier_of(SourceSettings(inference_enabled=True), 0, 0) == 2
    assert tier_of(SourceSettings(), 0, 3) is None                   # raw video only


def test_viewer_demand_adds_inference_and_budget_is_respected(make):
    p, _ = make(profile='low')
    p.reschedule()
    assert sum(p.allocation.values()) <= p.profile.max_inference_fps + 1e-6
    assert 'fixed:cam_02' not in p.allocation
    p.runtime['fixed:cam_02'].viewers.add(perception_module.Viewer(inference=True))
    p.reschedule()
    assert p.allocation['fixed:cam_02'] > 0 and p.inference_public('fixed:cam_02')['tier'] == 'viewed'


def test_viewer_keeps_only_the_newest_frame_and_honours_its_rate():
    async def scenario():
        v = perception_module.Viewer(fps=2)
        assert v.offer('a', 10.) and not v.offer('b', 10.2) and v.offer('c', 10.6)
        assert v.queue.qsize() == 1 and v.queue.get_nowait() == 'c'
        fast = perception_module.Viewer()
        for m in 'xyz':
            fast.offer(m, time.monotonic())
        assert fast.queue.get_nowait() == 'z'
    asyncio.run(scenario())


def test_render_gate_ages_low_priority_waiters():
    """A probe (priority 2) waiting while inference captures (priority 0) keep arriving is served after aging."""
    from atlas_vision.render_worker import PriorityGate

    async def scenario():
        gate, served = PriorityGate(aging_s=.05), []
        await gate.acquire(0)
        probe = asyncio.create_task(gate.acquire(2))
        await asyncio.sleep(0)
        for i in range(20):
            nxt = asyncio.create_task(gate.acquire(0))
            await asyncio.sleep(.02)
            gate.release()
            await asyncio.sleep(0)
            if probe.done():
                served.append(i)
                gate.release()
                await nxt
                break
            await nxt
        assert served and served[0] <= 8
        gate.release()
    asyncio.run(scenario())


# ------------------------------------------------------------------ contracts
def ts_interface_fields(name):
    """Field names of an exported interface of web/digital-twin/src/ops/cameraState.ts (the browser's contract)."""
    import re
    text = (ROOT.parent/'web/digital-twin/src/ops/cameraState.ts').read_text()
    body = re.search(r'export interface %s \{(.*?)\n\}' % name, text, re.S).group(1)
    body = re.sub(r'\{[^{}]*\}', '{}', re.sub(r'\{[^{}]*\}', '{}', body))   # nested object types
    return set(re.findall(r'(?:^|[;\n])\s*([a-z_]+):', body))   # required fields only (no '?')


def test_source_record_and_frame_header_match_the_browser_contract(make):
    p, _ = make()
    record = p.source_public('fixed:cam_06')
    missing = ts_interface_fields('CameraSource')-set(record)
    assert not missing, f'perception /sources record lacks fields the console reads: {missing}'
    from atlas_vision.sources import SourceFrame
    p.detector.identity, p.detector.device = {'id': 'test'}, 'cpu'
    frame = SourceFrame('fixed:cam_06', np.zeros((4, 6, 3), np.uint8), 1., 'sim', 1, time.time(), {})
    header = p.frame_header('fixed:cam_06', frame, 'preview', time.time())
    optional = {'detections', 'fps', 'timing_ms', 'state_age_ms', 'confidence_threshold', 'calibration', 'rejected', 'coverage_zones',
                'occupancy_contribution', 'jpeg_width', 'jpeg_height', 'replayed', 'replay_age_s'}   # added by process()/broadcast()/repack()
    missing = ts_interface_fields('FrameHeader')-set(header)-optional
    assert not missing, f'frame header lacks {missing}'
    assert header['inference']['ran'] is False and header['mode'] == 'preview'


def test_committed_perception_openapi_matches_the_routes():
    import export_openapi
    assert export_openapi.OUT.read_text() == export_openapi.build(), 'run vision/scripts/export_openapi.py'


def test_trackers_and_viewers_are_isolated_per_source(make):
    """Source isolation: each camera has its own tracker (ids prefixed by the source) and its own viewers; a frame of
    one source never reaches another source's viewer or tracker."""
    p, _ = make()
    det = [{'bbox_xyxy': [100, 100, 160, 220], 'confidence': .9, 'class_id': 0}]
    a = p.tracker_for('onboard:amr_01', p.specs['onboard:amr_01'], 'e', p.stats['onboard:amr_01'])
    b = p.tracker_for('onboard:amr_02', p.specs['onboard:amr_02'], 'e', p.stats['onboard:amr_02'])
    assert a is not b
    ra = rb = None
    for k in range(5):
        ra = a.update(det, 10.+k*.3)
        rb = b.update(det, 10.+k*.3)
    ids_a = {t.track_id for t in ra[0] if t is not None}
    ids_b = {t.track_id for t in rb[0] if t is not None}
    assert ids_a and ids_b and not ids_a & ids_b
    assert all(i.startswith('onboard:amr_01:') for i in ids_a) and all(i.startswith('onboard:amr_02:') for i in ids_b)
    # a stale stamp on one source does not disturb the other
    assert a.update(det, 1.) is None and b.update(det, 12.) is not None

    async def viewers():
        v1, v2 = perception_module.Viewer(), perception_module.Viewer()
        p.runtime['onboard:amr_01'].viewers.add(v1)
        p.runtime['onboard:amr_02'].viewers.add(v2)
        p.encode = lambda rgb, max_width=None: (b'jpeg', (rgb.shape[1], rgb.shape[0]))
        header = {'type': 'detections', 'source_id': 'onboard:amr_01', 'mode': 'preview'}
        await p.broadcast('onboard:amr_01', header, np.zeros((4, 6, 3), np.uint8))
        assert v1.queue.qsize() == 1 and v2.queue.qsize() == 0
    asyncio.run(viewers())


def test_runtime_override_reset_returns_to_profile_and_persisted(make):
    p, _ = make()
    p.apply_persisted('fixed:cam_03', {'inference_fps': 2}, 4)
    p.set_override('fixed:cam_03', {'inference_enabled': True, 'inference_fps': 6})
    assert p.runtime['fixed:cam_03'].settings_origin == 'runtime' and p.runtime['fixed:cam_03'].settings.inference_fps == 6
    p.clear_override('fixed:cam_03')
    rt = p.runtime['fixed:cam_03']
    assert rt.settings_origin == 'gateway' and rt.settings.inference_fps == 2 and not rt.settings.inference_enabled
