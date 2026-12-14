"""Trajectory value objects and the reader port: VisCo's input contract.

A ``TrajectorySet`` is what every estimator consumes, read from a TraTrac SSAM ``.trj``. It
carries *structure*, not a judgement of accuracy: TraTrac's output quality is TraTrac's
responsibility and is surfaced by the input-quality checks, never repaired here.

Units: time is seconds, lengths and positions are metres, speed is metres per second and
acceleration metres per second squared. Angles are radians in SSAM Cartesian (X right, Y up),
measured from +X.

Optional fields are ``None``, never a default: ``heading`` is ``None`` when the bumpers coincide,
and ``link_id``/``lane_id`` are ``None`` when unassigned. TraTrac writes
``0`` for an unassigned Link/Lane ID; the reader translates that to ``None``.
"""

from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol


class TrajectoryInputError(ValueError):
	"""A TraTrac file that does not satisfy the input contract. The message names the problem."""


@dataclass(frozen=True, slots=True)
class Observation:
	"""One vehicle at one instant."""

	vehicle_id: int
	time_s: float
	x: float
	y: float
	length: float
	width: float
	speed: float
	acceleration: float
	heading: float | None = None
	link_id: int | None = None
	lane_id: int | None = None


@dataclass(frozen=True, slots=True)
class TrajectorySet:
	"""All observations of one TraTrac run, in file order."""

	observations: tuple[Observation, ...]

	def __iter__(self) -> Iterator[Observation]:
		return iter(self.observations)

	def __len__(self) -> int:
		return len(self.observations)

	@property
	def vehicle_ids(self) -> frozenset[int]:
		return frozenset(o.vehicle_id for o in self.observations)

	@property
	def has_link_lane(self) -> bool:
		"""Whether any observation carries a Link or Lane ID."""
		return any(o.link_id is not None or o.lane_id is not None for o in self.observations)


class TrajectoryReader(Protocol):
	"""Reads one TraTrac file format into a ``TrajectorySet``.

	Raises ``TrajectoryInputError`` for any file that violates the contract. Never writes to
	the file it reads.
	"""

	def read(self, path: Path) -> TrajectorySet: ...
