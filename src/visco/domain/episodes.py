"""Episode value objects: the driving situations each Wiedemann 99 parameter is identified from.

An ``Episode`` is a labelled time span of one vehicle. Episodes of one vehicle never overlap, and
a sample that fits no rule belongs to no episode. Every threshold lives in ``EpisodeConfig`` so a
run records exactly which rules produced its episodes.
"""

from collections import Counter
from dataclasses import dataclass
from enum import StrEnum


class EpisodeType(StrEnum):
	FREE_FLOW = "free_flow"
	CAR_FOLLOWING = "car_following"
	STANDSTILL = "standstill"
	LANE_CHANGE = "lane_change"


class EpisodeConfigError(ValueError):
	"""An ``EpisodeConfig`` with a non-physical threshold."""


@dataclass(frozen=True, slots=True)
class EpisodeConfig:
	"""Thresholds for episode segmentation, each with its rationale.

	Rules, applied per sample, in priority order (a sample gets at most one label):

	1. lane change: the lane ID differs between two consecutive samples (both assigned, same
	link). The episode covers those two samples widened by ``lane_change_margin_s`` on each
	side, because the manoeuvre starts before the lane ID flips and the vehicle is still
	adjusting afterwards. Lane changes override every other label in that window.
	2. standstill: speed <= ``standstill_speed_mps``. Not zero, since tracker speed noise rarely
	reads exactly zero.
	3. car following: a leader in the same link and lane, ahead along the follower's direction of
	travel, with bumper gap <= ``max_following_gap_m``. Beyond that gap the leader no longer
	plausibly constrains the follower.
	4. free flow: moving and no such leader. Needs a lane ID to know the leader is absent, so a
	moving sample without link/lane stays unlabelled rather than guessed.

	Contiguous samples with the same label form an episode only if it lasts at least the
	type's minimum duration (``min_*_s``); shorter runs, for example a stop shorter than
	``min_standstill_s``, are dropped to unlabelled. A time gap above ``max_sample_gap_s``
	between consecutive samples of a vehicle ends the run, so tracking dropouts never bridge.
	"""

	standstill_speed_mps: float = 0.3
	min_standstill_s: float = 2.0
	max_following_gap_m: float = 40.0
	min_following_s: float = 3.0
	min_free_flow_s: float = 3.0
	lane_change_margin_s: float = 1.0
	max_sample_gap_s: float = 1.0

	def __post_init__(self) -> None:
		if self.standstill_speed_mps < 0:
			raise EpisodeConfigError("standstill_speed_mps must be >= 0")
		if self.max_following_gap_m <= 0:
			raise EpisodeConfigError("max_following_gap_m must be > 0")
		if self.max_sample_gap_s <= 0:
			raise EpisodeConfigError("max_sample_gap_s must be > 0")
		for name in (
			"min_standstill_s",
			"min_following_s",
			"min_free_flow_s",
			"lane_change_margin_s",
		):
			if getattr(self, name) < 0:
				raise EpisodeConfigError(f"{name} must be >= 0")

	def min_duration_s(self, episode_type: EpisodeType) -> float:
		return {
			EpisodeType.STANDSTILL: self.min_standstill_s,
			EpisodeType.CAR_FOLLOWING: self.min_following_s,
			EpisodeType.FREE_FLOW: self.min_free_flow_s,
			EpisodeType.LANE_CHANGE: 0.0,
		}[episode_type]


@dataclass(frozen=True, slots=True)
class Episode:
	vehicle_id: int
	type: EpisodeType
	start_s: float
	end_s: float

	@property
	def duration_s(self) -> float:
		return self.end_s - self.start_s


@dataclass(frozen=True, slots=True)
class EpisodeSet:
	"""Episodes ordered by vehicle then start time, with per-type counts."""

	episodes: tuple[Episode, ...]

	@property
	def counts(self) -> dict[EpisodeType, int]:
		"""Episode count for every type, zero included."""
		tally = Counter(e.type for e in self.episodes)
		return {t: tally[t] for t in EpisodeType}
