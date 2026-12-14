import copy
import json
from pathlib import Path
from typing import Any

import pytest
from jsonschema import Draft202012Validator

from visco.domain.parameters import (
	ConfidenceInterval,
	ParameterEstimate,
	ParameterSet,
	ParameterSetError,
	Provenance,
	RecoveryTest,
	Status,
	Support,
	Tier,
)

_SCHEMA = json.loads((Path(__file__).parents[3] / "docs" / "parameter_set.schema.json").read_text())
_VALIDATOR = Draft202012Validator(_SCHEMA)
_PROVENANCE = Provenance("0.1.0", "a" * 64, {"bootstrap_resamples": 1000})


def _direct() -> ParameterEstimate:
	return ParameterEstimate(
		name="CC0",
		value=1.5,
		unit="m",
		tier=Tier.DIRECT,
		status=Status.ESTIMATED,
		ci=ConfidenceInterval(1.3, 1.7, 0.95, "bootstrap"),
		support=Support("standstill", {"episodes": 42, "vehicles": 30}),
		provenance=_PROVENANCE,
	)


def _calibrated() -> ParameterEstimate:
	return ParameterEstimate(
		name="CC4",
		value=-6.0,
		unit="m/s",
		tier=Tier.CALIBRATED,
		status=Status.WEAK,
		ci=ConfidenceInterval(-9.0, -3.0, 0.95, "profile-likelihood"),
		support=Support(None, {"episodes": 7}),
		provenance=_PROVENANCE,
		recovery_test=RecoveryTest(passed=False),
	)


def _fallback() -> ParameterEstimate:
	return ParameterEstimate(
		name="CC1",
		value=0.9,
		unit="s",
		tier=Tier.FALLBACK,
		status=Status.DEFAULT_KEPT,
		ci=None,
		support=Support("following", {"episodes": 3}),
		provenance=_PROVENANCE,
	)


def _sample() -> ParameterSet:
	return ParameterSet((_direct(), _calibrated(), _fallback()))


def _errors(document: dict[str, Any]) -> list[str]:
	return [e.message for e in _VALIDATOR.iter_errors(document)]


def test_schema_is_itself_valid() -> None:
	Draft202012Validator.check_schema(_SCHEMA)


def test_round_trip_is_lossless() -> None:
	original = _sample()
	assert ParameterSet.from_dict(json.loads(json.dumps(original.to_dict()))) == original


def test_serialised_sample_validates_against_the_schema() -> None:
	assert _errors(_sample().to_dict()) == []


@pytest.mark.parametrize(
	"missing", ["tier", "status", "ci", "support", "provenance", "recovery_test"]
)
def test_missing_entry_field_fails_validation(missing: str) -> None:
	document = _sample().to_dict()
	del document["parameters"][0][missing]
	assert _errors(document)
	with pytest.raises(ParameterSetError):
		ParameterSet.from_dict(document)


def test_estimated_without_ci_fails_in_schema_and_domain() -> None:
	document = _sample().to_dict()
	document["parameters"][0]["ci"] = None
	assert _errors(document)
	with pytest.raises(ParameterSetError, match="requires a CI"):
		ParameterSet.from_dict(document)


def test_fallback_must_be_default_kept() -> None:
	document = _sample().to_dict()
	document["parameters"][2]["status"] = "estimated"
	assert _errors(document)
	with pytest.raises(ParameterSetError, match="tier F"):
		ParameterSet.from_dict(document)


def test_direct_cannot_claim_default_kept() -> None:
	document = copy.deepcopy(_sample().to_dict())
	document["parameters"][0]["status"] = "default-kept"
	assert _errors(document)
	with pytest.raises(ParameterSetError, match="tier F"):
		ParameterSet.from_dict(document)


def test_bad_input_hash_fails_validation() -> None:
	document = _sample().to_dict()
	document["parameters"][0]["provenance"]["input_sha256"] = "nothex"
	assert _errors(document)


def test_unsupported_schema_version_is_rejected() -> None:
	document = _sample().to_dict()
	document["schema_version"] = "2"
	assert _errors(document)
	with pytest.raises(ParameterSetError, match="schema_version"):
		ParameterSet.from_dict(document)


def test_duplicate_names_are_rejected() -> None:
	with pytest.raises(ParameterSetError, match="duplicate"):
		ParameterSet((_direct(), _direct()))


def test_inverted_ci_is_rejected() -> None:
	with pytest.raises(ParameterSetError, match="lower"):
		ConfidenceInterval(2.0, 1.0, 0.95, "bootstrap")
