import math
from pathlib import Path
import pytest
from atlas_scene.scene import Scene
from amr_lite_sim import robot_model
from amr_lite_sim.battery import Battery, BatteryConfig, station_at
from amr_lite_sim.node import parse_battery_initial
from amr_lite_sim.world import World

SCENE = Path(__file__).resolve().parents[2]/'atlas_scene/config/atlas_campus.scene.json'


def test_discharge_idle_and_driving_on_simulation_time():
    c = BatteryConfig(capacity_wh=1000., initial_pct=50.)
    idle, moving = Battery.create(c), Battery.create(c)
    for _ in range(3600):
        idle.step(1., 0., 0., '')
        moving.step(1., .6, 0., '')
    assert idle.energy_wh == pytest.approx(500.-c.idle_w, rel=1e-6)
    assert moving.energy_wh == pytest.approx(500.-(c.idle_w+c.drive_w_per_mps*.6), rel=1e-6)
    assert not idle.charging and idle.remaining_s() == pytest.approx(idle.energy_wh*3600/c.idle_w, rel=.01)


def test_charging_needs_dock_delay_and_tapers_and_never_overflows():
    c = BatteryConfig(capacity_wh=100., initial_pct=70., dock_delay_s=2.)
    b = Battery.create(c)
    b.step(1., 0., 0., 'charger_01')
    assert not b.charging                                  # docked 1 s < 2 s
    b.step(1., 0., 0., 'charger_01')
    assert b.charging and b.take_events() == [('charging_started', 'charger_01')]
    assert b.charge_power() == c.charge_w
    for _ in range(36000):
        b.step(1., 0., 0., 'charger_01')
    assert b.pct == pytest.approx(100.) and b.energy_wh <= c.capacity_wh
    b.step(1., .3, 0., '')                                 # leaves the charger
    assert not b.charging and b.take_events() == [('charging_stopped', 'charger_01')]


def test_station_at_radius():
    stations = [('charger_01', 63.4, 27.), ('charger_02', 63.4, 33.)]
    assert station_at(stations, 63.5, 27.2, .8) == 'charger_01'
    assert station_at(stations, 63.4, 30., .8) == ''


def test_parse_battery_initial():
    assert parse_battery_initial('amr_01:80, amr_02:15') == {'amr_01': 80., 'amr_02': 15.}
    assert parse_battery_initial('') == {}
    with pytest.raises(ValueError):
        parse_battery_initial('amr_01:150')


def test_world_battery_charges_at_charger_and_reports_state():
    world = World(Scene.load(SCENE), robot_model.load(), 'empty', robots=['amr_01', 'amr_02'],
                  battery_initial={'amr_02': 20.})
    r = world.robots['amr_01']
    r.drive.x, r.drive.y = 63.4, 27.                        # parked on charger_01
    for _ in range(500):
        world.step(.01)
    states = {s['id']: s for s in world.entity_states() if s['type'] == 'amr'}
    assert states['amr_01']['battery_charging'] and states['amr_01']['battery_station'] == 'charger_01'
    assert not states['amr_02']['battery_charging'] and states['amr_02']['battery_pct'] < 20.
    assert states['amr_01']['battery_capacity_wh'] == 1000.
    assert any(e['kind'] == 'charging_started' and e['entity'] == 'amr_01' for e in world.events)
    assert all(math.isfinite(states[k]['battery_remaining_s']) for k in states)
