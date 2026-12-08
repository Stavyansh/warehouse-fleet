"""Simulated robot battery (no ROS), v7.

The simulator has no battery, so the fleet adapter runs this model for each
robot and reports the state of charge (SoC) to Open-RMF. It uses the same
terms RMF uses to *predict* drain from the fleet config, so RMF's own
estimates and the "real" battery agree:

    power drawn = ambient power (electronics, always on)
                + friction power = friction coefficient * mass * g * speed

Charging: a robot standing still within CHARGER_RADIUS_M of its own charger
gains charging power = voltage * charging current.

The battery is deliberately small (scaled down) so that charging matters
inside a 30-minute run; a real AMR battery lasts a shift.
"""
from dataclasses import dataclass

G = 9.81
CHARGER_RADIUS_M = 0.4
STILL_MPS = 0.05


@dataclass
class BatteryParams:
    voltage: float = 24.0             # V
    capacity_ah: float = 1.0          # Ah -> 86.4 kJ at 24 V
    charging_current: float = 10.0    # A -> 240 W
    ambient_w: float = 20.0           # W
    mass: float = 20.0                # kg
    friction: float = 0.22            # rolling friction coefficient

    @classmethod
    def from_fleet_config(cls, rmf_fleet):
        """From the `rmf_fleet` section of the fleet YAML."""
        b, m = rmf_fleet['battery_system'], rmf_fleet['mechanical_system']
        return cls(voltage=b['voltage'], capacity_ah=b['capacity'],
                   charging_current=b['charging_current'],
                   ambient_w=rmf_fleet['ambient_system']['power'],
                   mass=m['mass'], friction=m['friction_coefficient'])

    @property
    def capacity_j(self):
        return self.voltage * self.capacity_ah * 3600.0

    @property
    def charge_w(self):
        return self.voltage * self.charging_current

    def drain_w(self, speed):
        return self.ambient_w + self.friction * self.mass * G * abs(speed)

    def trip_soc(self, distance_m, speed, wait_s=0.0):
        """SoC a trip of `distance_m` at `speed` (plus `wait_s` standing) uses."""
        t = distance_m / speed if speed > 0 else 0.0
        e = self.drain_w(speed) * t + self.ambient_w * wait_s
        return e / self.capacity_j


class Battery:
    def __init__(self, params, soc=1.0):
        self.p, self.soc = params, float(soc)

    def step(self, dt, speed, at_charger):
        """Advance dt seconds. Returns True while charging."""
        charging = at_charger and abs(speed) < STILL_MPS
        if charging:
            power = self.p.charge_w - self.p.ambient_w
        else:
            power = -self.p.drain_w(speed)
        self.soc = min(1.0, max(0.0, self.soc + power * dt / self.p.capacity_j))
        return charging

    @property
    def flat(self):
        return self.soc <= 0.0
