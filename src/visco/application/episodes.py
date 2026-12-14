"""Segment trajectories into labelled episodes. See ``EpisodeConfig`` for the rules.

Input observations are only read: nothing is smoothed, filtered or rewritten.
"""

import math
from collections import defaultdict

from visco.domain.episodes import Episode, EpisodeConfig, EpisodeSet, EpisodeType
from visco.domain.trajectory import Observation, TrajectorySet

_TIME_KEY_DECIMALS = 6


def segment_episodes(trajectories: TrajectorySet, config: EpisodeConfig) -> EpisodeSet:
	by_vehicle: dict[int, list[Observation]] = defaultdict(list)
	by_time: dict[float, list[Observation]] = defaultdict(list)
	for obs in trajectories:
		by_vehicle[obs.vehicle_id].append(obs)
		by_time[_time_key(obs.time_s)].append(obs)

	episodes: list[Episode] = []
	for vehicle_id in sorted(by_vehicle):
		samples = sorted(by_vehicle[vehicle_id], key=lambda o: o.time_s)
		labels = _label_samples(samples, by_time, config)
		episodes.extend(_runs(vehicle_id, samples, labels, config))
	return EpisodeSet(tuple(episodes))


def _time_key(time_s: float) -> float:
	return round(time_s, _TIME_KEY_DECIMALS)


def _label_samples(
	samples: list[Observation],
	by_time: dict[float, list[Observation]],
	config: EpisodeConfig,
) -> list[EpisodeType | None]:
	labels: list[EpisodeType | None] = []
	for i, obs in enumerate(samples):
		if obs.speed <= config.standstill_speed_mps:
			labels.append(EpisodeType.STANDSTILL)
		elif obs.link_id is None or obs.lane_id is None:
			labels.append(None)
		else:
			direction = _direction(samples, i)
			if direction is None:
				labels.append(None)
			elif _has_leader(obs, direction, by_time[_time_key(obs.time_s)], config):
				labels.append(EpisodeType.CAR_FOLLOWING)
			else:
				labels.append(EpisodeType.FREE_FLOW)
	_apply_lane_changes(samples, labels, config)
	return labels


def _apply_lane_changes(
	samples: list[Observation], labels: list[EpisodeType | None], config: EpisodeConfig
) -> None:
	for i in range(1, len(samples)):
		a, b = samples[i - 1], samples[i]
		if (
			a.lane_id is None
			or b.lane_id is None
			or a.link_id != b.link_id
			or a.lane_id == b.lane_id
			or b.time_s - a.time_s > config.max_sample_gap_s
		):
			continue
		lo, hi = a.time_s - config.lane_change_margin_s, b.time_s + config.lane_change_margin_s
		for j, obs in enumerate(samples):
			if lo <= obs.time_s <= hi:
				labels[j] = EpisodeType.LANE_CHANGE


def _direction(samples: list[Observation], i: int) -> tuple[float, float] | None:
	"""Unit direction of travel: the heading, else the displacement to a neighbouring sample."""
	obs = samples[i]
	if obs.heading is not None:
		return math.cos(obs.heading), math.sin(obs.heading)
	if i + 1 < len(samples):
		other, sign = samples[i + 1], 1.0
	elif i > 0:
		other, sign = samples[i - 1], -1.0
	else:
		return None
	dx, dy = other.x - obs.x, other.y - obs.y
	norm = math.hypot(dx, dy)
	if norm == 0:
		return None
	return sign * dx / norm, sign * dy / norm


def _has_leader(
	follower: Observation,
	direction: tuple[float, float],
	concurrent: list[Observation],
	config: EpisodeConfig,
) -> bool:
	for other in concurrent:
		if (
			other.vehicle_id == follower.vehicle_id
			or other.link_id != follower.link_id
			or other.lane_id != follower.lane_id
		):
			continue
		ahead = (other.x - follower.x) * direction[0] + (other.y - follower.y) * direction[1]
		gap = ahead - (other.length + follower.length) / 2
		if ahead > 0 and gap <= config.max_following_gap_m:
			return True
	return False


def _runs(
	vehicle_id: int,
	samples: list[Observation],
	labels: list[EpisodeType | None],
	config: EpisodeConfig,
) -> list[Episode]:
	episodes: list[Episode] = []
	start = 0
	for i in range(1, len(samples) + 1):
		ends_run = (
			i == len(samples)
			or labels[i] != labels[start]
			or samples[i].time_s - samples[i - 1].time_s > config.max_sample_gap_s
		)
		if not ends_run:
			continue
		label = labels[start]
		if label is not None:
			begin, end = samples[start].time_s, samples[i - 1].time_s
			if end - begin >= config.min_duration_s(label) and (
				end > begin or label == EpisodeType.LANE_CHANGE
			):
				episodes.append(Episode(vehicle_id, label, begin, end))
		start = i
	return episodes
