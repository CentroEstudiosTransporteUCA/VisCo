"""Seeded synthetic platoons driven by a Wiedemann 99 follower with known parameters.

The ground truth is the ``W99Truth`` handed to ``generate_platoon``; the C005 recovery test
checks that VisCo's estimators get it back. The same seed always yields the same trajectories.

The follower is a *simplified* W99: it keeps the regime structure (free driving, closing,
following, emergency) and uses CC0-CC9 with their W99 meaning, but not every refinement of
PTV's implementation. It is a generator of known ground truth, not a Vissim replica.

Geometry: one straight single-lane road along +X, Link 1 / Lane 1, vehicles ``length`` long.
Speed is m/s and acceleration m/s^2, as in ``TrajectorySet``.
"""

import random
import struct
from dataclasses import dataclass
from pathlib import Path

from visco.domain.trajectory import Observation, TrajectorySet

_FREE_FLOW_REFERENCE_SPEED = 80.0 / 3.6  # CC9 applies at 80 km/h in W99
_MAX_BRAKING = 9.0  # m/s^2, emergency regime cap
_COMFORT_BRAKING = 3.0  # m/s^2, closing regime cap


@dataclass(frozen=True, slots=True)
class W99Truth:
	"""Wiedemann 99 parameters (Vissim defaults unless overridden)."""

	cc0: float = 1.5  # standstill distance, m
	cc1: float = 0.9  # headway time, s
	cc2: float = 4.0  # following variation, m
	cc3: float = -8.0  # threshold for entering following, s
	cc4: float = -0.35  # negative following threshold, m/s
	cc5: float = 0.35  # positive following threshold, m/s
	cc6: float = 11.44  # speed dependency of oscillation, 1/(m s)
	cc7: float = 0.25  # oscillation acceleration, m/s^2
	cc8: float = 3.5  # standstill acceleration, m/s^2
	cc9: float = 1.5  # acceleration at 80 km/h, m/s^2


@dataclass(frozen=True, slots=True)
class PlatoonConfig:
	vehicles: int = 5
	duration_s: float = 120.0
	step_s: float = 0.1
	vehicle_length: float = 4.5
	vehicle_width: float = 1.8
	desired_speed: float = 14.0
	lead_speed_sigma: float = 0.3  # std of the lead's speed random-walk step, m/s per s
	initial_gap: float = 40.0


@dataclass(frozen=True, slots=True)
class SyntheticPlatoon:
	trajectories: TrajectorySet
	truth: W99Truth
	seed: int


def follower_acceleration(
	truth: W99Truth, speed: float, lead_speed: float, gap: float, desired_speed: float
) -> float:
	"""Acceleration of a W99 follower given its speed, the lead's speed and the net gap."""
	dv = lead_speed - speed  # negative: closing
	abx = truth.cc0 + truth.cc1 * speed  # desired minimum following gap
	sdx = abx + truth.cc2 * (1.0 + (speed / _FREE_FLOW_REFERENCE_SPEED))  # following upper bound
	sdv = (gap - truth.cc0) / truth.cc3 if truth.cc3 else 0.0  # closing threshold, m/s
	free_acc = max(
		0.0,
		truth.cc8 - (truth.cc8 - truth.cc9) * min(speed / _FREE_FLOW_REFERENCE_SPEED, 1.0),
	)
	if speed >= desired_speed:
		free_acc = 0.0

	if gap < abx:  # emergency / too close
		need = max(0.0, -dv) ** 2 / (2.0 * max(gap - truth.cc0, 0.1))
		return -min(max(need, 0.5 * _COMFORT_BRAKING + (abx - gap)), _MAX_BRAKING)
	if gap > sdx and dv > sdv:  # free driving
		return free_acc
	if dv < sdv:  # closing: brake to reach ABX with matched speed
		need = dv**2 / (2.0 * max(gap - abx, 0.1))
		return -min(need, _COMFORT_BRAKING)
	# following: hold speed, oscillate around it
	if dv < truth.cc4:
		return -min(abs(dv) * 0.5, _COMFORT_BRAKING)
	if dv > truth.cc5 and gap > abx:
		return min(truth.cc7, free_acc)
	return 0.0


def generate_platoon(
	seed: int, truth: W99Truth | None = None, config: PlatoonConfig | None = None
) -> SyntheticPlatoon:
	"""A platoon: a speed random-walk lead followed by W99 followers. Reproducible from ``seed``."""
	truth = truth or W99Truth()
	config = config or PlatoonConfig()
	rng = random.Random(seed)
	steps = round(config.duration_s / config.step_s) + 1
	dt = config.step_s
	n = config.vehicles

	# State per vehicle: front-bumper-to-front-bumper distance behind the lead.
	speed = [config.desired_speed * 0.8] * n
	position = [-(config.initial_gap + config.vehicle_length) * i for i in range(n)]
	observations: list[Observation] = []
	for step in range(steps):
		time_s = step * dt
		acc = [0.0] * n
		# Lead: bounded speed random walk toward the desired speed.
		drift = (config.desired_speed - speed[0]) * 0.05
		target = speed[0] + drift * dt + rng.gauss(0.0, config.lead_speed_sigma) * dt**0.5
		target = min(max(target, 0.0), config.desired_speed * 1.2)
		acc[0] = (target - speed[0]) / dt
		for i in range(1, n):
			gap = position[i - 1] - position[i] - config.vehicle_length
			acc[i] = follower_acceleration(truth, speed[i], speed[i - 1], gap, config.desired_speed)
		for i in range(n):
			observations.append(
				Observation(
					vehicle_id=i + 1,
					time_s=time_s,
					x=position[i],
					y=0.0,
					length=config.vehicle_length,
					width=config.vehicle_width,
					speed=speed[i],
					acceleration=acc[i],
					heading=0.0,
					link_id=1,
					lane_id=1,
				)
			)
		for i in range(n):
			new_speed = max(0.0, speed[i] + acc[i] * dt)
			position[i] += 0.5 * (speed[i] + new_speed) * dt
			speed[i] = new_speed
	return SyntheticPlatoon(TrajectorySet(tuple(observations)), truth, seed)


def write_trj(trajectories: TrajectorySet, path: Path) -> None:
	"""Write a metric little-endian SSAM v1.04 ``.trj`` that ``TrjTrajectoryReader`` reads back."""
	out = struct.pack("<Bcf", 0, b"L", 1.04)
	out += struct.pack("<BBfiiii", 1, 1, 1.0, 0, 0, 0, 0)
	current: float | None = None
	for o in trajectories:
		if o.time_s != current:
			out += struct.pack("<Bf", 2, o.time_s)
			current = o.time_s
		half = o.length / 2.0
		out += struct.pack(
			"<BiiBffffffff",
			3,
			o.vehicle_id,
			o.link_id or 0,
			o.lane_id or 0,
			o.x + half,
			o.y,
			o.x - half,
			o.y,
			o.length,
			o.width,
			o.speed,
			o.acceleration,
		)
	path.write_bytes(out)
