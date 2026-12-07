"""Simulated AMR battery (Phase 11).

A deliberately simple energy model integrated on simulation time, so a paused or slowed engine drains nothing extra:

    discharge power  P = idle_w + drive_w_per_mps*|v| + turn_w_per_radps*|w|          (W)
    charging         only when the robot is stationary (|v| < 1 cm/s, |w| < .02 rad/s) with its centre within
                     ``dock_radius_m`` of a ``charging`` station of the scene for ``dock_delay_s``; constant power up to
                     ``taper_pct``, then a linear taper to ``taper_floor`` of it at 100 %

The defaults (1 kWh pack, ~35 W hotel load, ~140 W cruising at 0.6 m/s, 500 W charger) are of the order of a small
indoor AMR; they are configuration, not a measured vehicle. ``remaining_s`` is the time to empty at the recent average
discharge power (EMA), or the time to full while charging. The battery never stops the robot: the Gateway raises
low/critical alerts and the operator (or a mission) decides to recharge.
"""
from dataclasses import dataclass, field
import math


@dataclass
class BatteryConfig:
    capacity_wh: float = 1000.
    initial_pct: float = 90.
    idle_w: float = 35.
    drive_w_per_mps: float = 175.
    turn_w_per_radps: float = 40.
    charge_w: float = 500.
    taper_pct: float = 80.
    taper_floor: float = .1
    dock_radius_m: float = .8
    dock_delay_s: float = 2.
    ema_tau_s: float = 120.


@dataclass
class Battery:
    config: BatteryConfig
    energy_wh: float = 0.
    charging: bool = False
    station: str = ''
    docked_s: float = 0.
    avg_w: float = 0.
    charge_rate_w: float = 0.
    events: list = field(default_factory=list)

    @classmethod
    def create(cls, config, initial_pct=None):
        pct = config.initial_pct if initial_pct is None else initial_pct
        b = cls(config)
        b.energy_wh = config.capacity_wh*min(100., max(0., float(pct)))/100.
        b.avg_w = config.idle_w
        return b

    @property
    def pct(self):
        return 100.*self.energy_wh/self.config.capacity_wh

    def charge_power(self):
        c, pct = self.config, self.pct
        if pct >= 100.:
            return 0.
        if pct <= c.taper_pct:
            return c.charge_w
        frac = (pct-c.taper_pct)/max(1e-6, 100.-c.taper_pct)
        return c.charge_w*(1.-frac*(1.-c.taper_floor))

    def step(self, dt, v, w, station):
        """Advance ``dt`` simulated seconds. ``station``: id of the charging station the stationary robot is at, or ''."""
        c = self.config
        previous = self.station
        if station and station == self.station:
            self.docked_s += dt
        else:
            self.station, self.docked_s = station, (dt if station else 0.)
        draw = c.idle_w+c.drive_w_per_mps*abs(v)+c.turn_w_per_radps*abs(w)
        alpha = min(1., dt/c.ema_tau_s)
        charging = bool(station) and self.docked_s >= c.dock_delay_s
        if charging != self.charging:
            self.events.append(('charging_started' if charging else 'charging_stopped', station or previous))
            self.charging = charging
        if charging:
            # A full pack stays full: the charger then supplies the hotel load (float charge).
            self.charge_rate_w = self.charge_power() if self.pct < 100. else draw
            self.energy_wh += (self.charge_rate_w-draw)*dt/3600.
        else:
            self.charge_rate_w = 0.
            self.avg_w += alpha*(draw-self.avg_w)
            self.energy_wh -= draw*dt/3600.
        self.energy_wh = min(c.capacity_wh, max(0., self.energy_wh))

    def remaining_s(self):
        c = self.config
        if self.charging:
            net = self.charge_rate_w-c.idle_w
            if self.pct >= 99.95:
                return 0.
            return (c.capacity_wh-self.energy_wh)*3600./net if net > 1e-6 else math.inf
        return self.energy_wh*3600./max(self.avg_w, 1e-6)

    def state(self):
        remaining = self.remaining_s()
        return dict(battery_pct=round(self.pct, 3), battery_charging=self.charging,
                    battery_energy_wh=self.energy_wh, battery_capacity_wh=self.config.capacity_wh,
                    battery_remaining_s=remaining if math.isfinite(remaining) else -1.,
                    battery_station=self.station if self.charging else '')

    def take_events(self):
        out, self.events = self.events, []
        return out


def charging_stations(scene):
    return [(s['id'], float(s['pose'][0]), float(s['pose'][1])) for s in scene.section('stations') if s.get('kind') == 'charging']


def station_at(stations, x, y, radius):
    best, best_d = '', radius
    for sid, sx, sy in stations:
        d = math.hypot(x-sx, y-sy)
        if d <= best_d:
            best, best_d = sid, d
    return best
