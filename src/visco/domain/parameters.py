"""Parameter-set value objects: VisCo's output contract.

Every Wiedemann 99 estimate says how it was obtained and how far to trust it. A
``ParameterSet`` is the single shape that estimators produce and that the sufficiency report and
the Vissim writer consume; ``docs/parameter_set.schema.json`` is its serialised form.

Tier says *how* a value was obtained: ``D`` direct from data distributions, ``C`` calibrated by an
optimiser, ``F`` the Vissim default kept. Status says *how far to trust it*:

- ``estimated``: the data supported the estimate.
- ``weak``: an estimate exists but the data barely supports it; never present it as calibrated.
- ``default-kept``: no estimate; the Vissim default is kept.

Fallback rule: a ``D`` parameter whose data-support check fails drops to tier ``F`` with status
``default-kept``. A ``C`` parameter may only be ``estimated`` if its recovery test (C005) passed;
``recovery_test`` makes that dependency expressible, and the check itself lives with C005.
"""

from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from typing import Any

SCHEMA_VERSION = "1"


class ParameterSetError(ValueError):
	"""A parameter set or entry that violates the output contract. The message names the problem."""


class Tier(StrEnum):
	DIRECT = "D"
	CALIBRATED = "C"
	FALLBACK = "F"


class Status(StrEnum):
	ESTIMATED = "estimated"
	WEAK = "weak"
	DEFAULT_KEPT = "default-kept"


@dataclass(frozen=True, slots=True)
class ConfidenceInterval:
	lower: float
	upper: float
	level: float
	method: str

	def __post_init__(self) -> None:
		if self.lower > self.upper:
			raise ParameterSetError(f"CI lower {self.lower} exceeds upper {self.upper}")
		if not 0.0 < self.level < 1.0:
			raise ParameterSetError(f"CI level must be in (0, 1), got {self.level}")


@dataclass(frozen=True, slots=True)
class Support:
	"""The data behind an estimate: counts per kind of evidence and the episode type used."""

	episode_type: str | None
	counts: Mapping[str, int]


@dataclass(frozen=True, slots=True)
class RecoveryTest:
	"""Outcome of the C005 recovery test for a calibrated parameter."""

	passed: bool


@dataclass(frozen=True, slots=True)
class Provenance:
	visco_version: str
	input_sha256: str
	config: Mapping[str, Any]


@dataclass(frozen=True, slots=True)
class ParameterEstimate:
	name: str
	value: float
	unit: str
	tier: Tier
	status: Status
	ci: ConfidenceInterval | None
	support: Support
	provenance: Provenance
	recovery_test: RecoveryTest | None = None

	def __post_init__(self) -> None:
		if (self.tier is Tier.FALLBACK) != (self.status is Status.DEFAULT_KEPT):
			raise ParameterSetError(
				f"{self.name}: tier F and status default-kept go together, "
				f"got tier {self.tier} with status {self.status}"
			)
		if self.ci is None and self.status is not Status.DEFAULT_KEPT:
			raise ParameterSetError(f"{self.name}: status {self.status} requires a CI")


@dataclass(frozen=True, slots=True)
class ParameterSet:
	parameters: tuple[ParameterEstimate, ...]
	schema_version: str = SCHEMA_VERSION

	def __post_init__(self) -> None:
		if self.schema_version != SCHEMA_VERSION:
			raise ParameterSetError(f"unsupported schema_version {self.schema_version!r}")
		names = [p.name for p in self.parameters]
		if len(set(names)) != len(names):
			raise ParameterSetError("duplicate parameter names")

	def to_dict(self) -> dict[str, Any]:
		return {
			"schema_version": self.schema_version,
			"parameters": [_estimate_to_dict(p) for p in self.parameters],
		}

	@classmethod
	def from_dict(cls, data: Mapping[str, Any]) -> "ParameterSet":
		try:
			return cls(
				parameters=tuple(_estimate_from_dict(p) for p in data["parameters"]),
				schema_version=data["schema_version"],
			)
		except (KeyError, TypeError, ValueError) as error:
			if isinstance(error, ParameterSetError):
				raise
			raise ParameterSetError(f"malformed parameter set: {error!r}") from error


def _estimate_to_dict(p: ParameterEstimate) -> dict[str, Any]:
	return {
		"name": p.name,
		"value": p.value,
		"unit": p.unit,
		"tier": p.tier.value,
		"status": p.status.value,
		"ci": None
		if p.ci is None
		else {
			"lower": p.ci.lower,
			"upper": p.ci.upper,
			"level": p.ci.level,
			"method": p.ci.method,
		},
		"support": {"episode_type": p.support.episode_type, "counts": dict(p.support.counts)},
		"provenance": {
			"visco_version": p.provenance.visco_version,
			"input_sha256": p.provenance.input_sha256,
			"config": dict(p.provenance.config),
		},
		"recovery_test": None if p.recovery_test is None else {"passed": p.recovery_test.passed},
	}


def _estimate_from_dict(d: Mapping[str, Any]) -> ParameterEstimate:
	ci = d["ci"]
	recovery = d["recovery_test"]
	return ParameterEstimate(
		name=d["name"],
		value=d["value"],
		unit=d["unit"],
		tier=Tier(d["tier"]),
		status=Status(d["status"]),
		ci=None if ci is None else ConfidenceInterval(**ci),
		support=Support(
			episode_type=d["support"]["episode_type"], counts=dict(d["support"]["counts"])
		),
		provenance=Provenance(
			visco_version=d["provenance"]["visco_version"],
			input_sha256=d["provenance"]["input_sha256"],
			config=dict(d["provenance"]["config"]),
		),
		recovery_test=None if recovery is None else RecoveryTest(passed=recovery["passed"]),
	)
