import math
import struct
from pathlib import Path

import pytest

from visco.domain.trajectory import (
	TrajectoryInputError,
	TrajectorySet,
)
from visco.infrastructure.io.trj_reader import TrjTrajectoryReader

# A vehicle: (id, link, lane, fx, fy, rx, ry, length, width, speed, acceleration)
_Vehicle = tuple[int, int, int, float, float, float, float, float, float, float, float]
_CAR: _Vehicle = (1, 0, 0, 14.0, 20.0, 10.0, 20.0, 4.0, 1.8, 12.5, -0.5)


def _trj(
	frames: list[tuple[float, list[_Vehicle]]],
	*,
	order: str = "<",
	version: float = 1.04,
	units: int = 1,
	scale: float = 1.0,
	z: bool | None = None,
) -> bytes:
	endian = b"L" if order == "<" else b"B"
	out = struct.pack(f"{order}Bcf", 0, endian, version)
	if z is not None:
		out += struct.pack("B", int(z))
	out += struct.pack(f"{order}BBfiiii", 1, units, scale, 0, 0, 100, 100)
	for time_s, vehicles in frames:
		out += struct.pack(f"{order}Bf", 2, time_s)
		for v in vehicles:
			out += struct.pack(f"{order}BiiBffffffff", 3, *v)
			if z:
				out += struct.pack(f"{order}ff", 0.0, 0.0)
	return out


def _read(tmp_path: Path, data: bytes) -> TrajectorySet:
	path = tmp_path / "t.trj"
	path.write_bytes(data)
	return TrjTrajectoryReader().read(path)


def test_reads_a_single_vehicle(tmp_path: Path) -> None:
	result = _read(tmp_path, _trj([(0.5, [_CAR])]))

	assert len(result) == 1
	(obs,) = result.observations
	assert (obs.vehicle_id, obs.time_s) == (1, 0.5)
	assert (obs.x, obs.y) == (12.0, 20.0)
	assert obs.heading == pytest.approx(0.0)
	assert (obs.length, obs.speed, obs.acceleration) == (4.0, 12.5, -0.5)
	assert obs.width == pytest.approx(1.8)
	# TraTrac's 0 means "unassigned": explicit None.
	assert (obs.link_id, obs.lane_id) == (None, None)
	assert not result.has_link_lane


def test_counts_match_the_source(tmp_path: Path) -> None:
	other: _Vehicle = (2, 3, 1, 5.0, 5.0, 5.0, 1.0, 4.0, 1.8, 3.0, 0.0)
	result = _read(tmp_path, _trj([(0.0, [_CAR, other]), (0.1, [_CAR]), (0.2, [])]))

	assert len(result) == 3
	assert result.vehicle_ids == {1, 2}
	assert [o.time_s for o in result] == pytest.approx([0.0, 0.0, 0.1])
	second_vehicle = result.observations[1]
	assert (second_vehicle.link_id, second_vehicle.lane_id) == (3, 1)
	assert second_vehicle.heading == pytest.approx(math.pi / 2)
	assert result.has_link_lane


def test_scale_applies_to_positions_only(tmp_path: Path) -> None:
	result = _read(tmp_path, _trj([(0.0, [_CAR])], scale=0.25))
	(obs,) = result.observations
	assert (obs.x, obs.y) == (3.0, 5.0)
	assert (obs.length, obs.speed) == (4.0, 12.5)


def test_big_endian(tmp_path: Path) -> None:
	result = _read(tmp_path, _trj([(0.5, [_CAR])], order=">"))
	assert result.observations[0].x == 12.0


@pytest.mark.parametrize("z", [False, True])
def test_v3_with_and_without_z(tmp_path: Path, z: bool) -> None:
	result = _read(tmp_path, _trj([(0.0, [_CAR, _CAR])], version=3.0, z=z))
	assert len(result) == 2


def test_coincident_bumpers_have_no_heading(tmp_path: Path) -> None:
	parked: _Vehicle = (4, 0, 0, 9.0, 9.0, 9.0, 9.0, 4.0, 1.8, 0.0, 0.0)
	assert _read(tmp_path, _trj([(0.0, [parked])])).observations[0].heading is None


def test_empty_file_is_rejected(tmp_path: Path) -> None:
	with pytest.raises(TrajectoryInputError, match="file is empty"):
		_read(tmp_path, b"")


def test_header_only_file_is_rejected(tmp_path: Path) -> None:
	with pytest.raises(TrajectoryInputError, match="no vehicle records"):
		_read(tmp_path, _trj([(0.0, [])]))


def test_unsupported_version_names_it(tmp_path: Path) -> None:
	with pytest.raises(TrajectoryInputError, match="unsupported SSAM version 2"):
		_read(tmp_path, _trj([(0.0, [_CAR])], version=2.0))


def test_english_units_are_rejected(tmp_path: Path) -> None:
	with pytest.raises(TrajectoryInputError, match="only metric"):
		_read(tmp_path, _trj([(0.0, [_CAR])], units=0))


def test_not_a_trj_is_rejected(tmp_path: Path) -> None:
	with pytest.raises(TrajectoryInputError, match="first record type"):
		_read(tmp_path, b"PAR1" + bytes(40))


def test_bad_endianness_byte_is_rejected(tmp_path: Path) -> None:
	data = bytearray(_trj([(0.0, [_CAR])]))
	data[1] = ord("X")
	with pytest.raises(TrajectoryInputError, match="endianness"):
		_read(tmp_path, bytes(data))


def test_truncated_file_is_rejected(tmp_path: Path) -> None:
	with pytest.raises(TrajectoryInputError, match="truncated or malformed"):
		_read(tmp_path, _trj([(0.0, [_CAR])])[:-5])


def test_vehicle_before_timestep_is_rejected(tmp_path: Path) -> None:
	data = _trj([])
	data += struct.pack("<BiiBffffffff", 3, *_CAR)
	with pytest.raises(TrajectoryInputError, match="before any TIMESTEP"):
		_read(tmp_path, data)


def test_unknown_record_type_is_rejected(tmp_path: Path) -> None:
	with pytest.raises(TrajectoryInputError, match="unknown record type 9"):
		_read(tmp_path, _trj([]) + b"\x09")


def test_missing_file_is_rejected(tmp_path: Path) -> None:
	with pytest.raises(TrajectoryInputError, match="not readable"):
		TrjTrajectoryReader().read(tmp_path / "nope.trj")
