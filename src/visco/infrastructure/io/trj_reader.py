"""Reads an SSAM ``.trj`` (v1.04, and v3.0 with or without Z) into a ``TrajectorySet``.

Layout (see TraTrac's ``SSAM File Format`` PDFs): one FORMAT record, one DIMENSIONS record, then
a TIMESTEP followed by its VEHICLE records, repeated until EOF. The first byte is a record type
(0 FORMAT, 1 DIMENSIONS, 2 TIMESTEP, 3 VEHICLE); multi-byte values honour the endianness byte in
FORMAT. Only metric files are accepted.

Front/Rear X/Y are in grid units and are multiplied by the DIMENSIONS scale; Length, Width,
Speed and Acceleration are already metric and are not. Coordinates stay in SSAM's Cartesian frame
(Y up). The position is the midpoint of the front and rear bumpers and the heading points rear to
front; a vehicle whose bumpers coincide has no heading (``None``). A Link/Lane ID of 0 is
TraTrac's "unassigned" and becomes ``None``.
"""

import math
import struct
from pathlib import Path

from visco.domain.trajectory import (
	Observation,
	TrajectoryInputError,
	TrajectorySet,
)

_FORMAT_RECORD = 0
_DIMENSIONS_RECORD = 1
_TIMESTEP_RECORD = 2
_VEHICLE_RECORD = 3

_METRIC_UNITS = 1
_UNASSIGNED_ID = 0
_ENDIANNESS = {ord("L"): "<", ord("B"): ">"}


class TrjTrajectoryReader:
	"""``TrajectoryReader`` for SSAM ``.trj`` files."""

	def read(self, path: Path) -> TrajectorySet:
		try:
			data = path.read_bytes()
		except OSError as exc:
			raise TrajectoryInputError(f"{path} is not readable: {exc}") from exc
		try:
			observations = _parse(data)
		except TrajectoryInputError as exc:
			raise TrajectoryInputError(f"{path}: {exc}") from exc
		except (struct.error, IndexError) as exc:
			raise TrajectoryInputError(f"{path} is a truncated or malformed .trj: {exc}") from exc
		if not observations:
			raise TrajectoryInputError(f"{path} contains no vehicle records.")
		return TrajectorySet(tuple(observations))


def _parse(data: bytes) -> list[Observation]:
	if not data:
		raise TrajectoryInputError("the file is empty.")
	if data[0] != _FORMAT_RECORD:
		raise TrajectoryInputError(
			f"not an SSAM .trj: the first record type is {data[0]}, expected FORMAT (0)."
		)
	if len(data) < 2 or data[1] not in _ENDIANNESS:
		raise TrajectoryInputError("the FORMAT record's endianness byte is not 'L' or 'B'.")
	order = _ENDIANNESS[data[1]]

	(version,) = struct.unpack_from(f"{order}f", data, 2)
	has_z_option = _has_z_option(version)
	offset = 6
	has_z = False
	if has_z_option:
		has_z = data[offset] != 0
		offset += 1

	dimensions = struct.Struct(f"{order}BBfiiii")
	_, units, scale, *_ = dimensions.unpack_from(data, offset)
	offset += dimensions.size
	if units != _METRIC_UNITS:
		raise TrajectoryInputError(f"unsupported units flag {units}; only metric (1) is accepted.")
	if not scale > 0.0:
		raise TrajectoryInputError(f"the DIMENSIONS scale must be positive, got {scale}.")

	timestep = struct.Struct(f"{order}Bf")
	vehicle = struct.Struct(f"{order}BiiBffffffff" + ("ff" if has_z else ""))

	observations: list[Observation] = []
	time_s: float | None = None
	while offset < len(data):
		record_type = data[offset]
		if record_type == _TIMESTEP_RECORD:
			_, time_s = timestep.unpack_from(data, offset)
			offset += timestep.size
		elif record_type == _VEHICLE_RECORD:
			if time_s is None:
				raise TrajectoryInputError("a VEHICLE record appears before any TIMESTEP record.")
			_, vehicle_id, link, lane, fx, fy, rx, ry, length, width, speed, accel, *_ = (
				vehicle.unpack_from(data, offset)
			)
			offset += vehicle.size
			observations.append(
				_observation(
					vehicle_id,
					time_s,
					(fx * scale, fy * scale),
					(rx * scale, ry * scale),
					length,
					width,
					speed,
					accel,
					link,
					lane,
				)
			)
		else:
			raise TrajectoryInputError(f"unknown record type {record_type} at byte {offset}.")
	return observations


def _has_z_option(version: float) -> bool:
	"""Whether FORMAT carries the v3.0 Z-value-option byte. Rejects any other version."""
	if math.isclose(version, 1.04, abs_tol=0.005):
		return False
	if math.isclose(version, 3.0, abs_tol=0.005):
		return True
	raise TrajectoryInputError(f"unsupported SSAM version {version:g}; supported: 1.04 and 3.0.")


def _observation(
	vehicle_id: int,
	time_s: float,
	front: tuple[float, float],
	rear: tuple[float, float],
	length: float,
	width: float,
	speed: float,
	acceleration: float,
	link_id: int,
	lane_id: int,
) -> Observation:
	dx, dy = front[0] - rear[0], front[1] - rear[1]
	return Observation(
		vehicle_id=vehicle_id,
		time_s=time_s,
		x=(front[0] + rear[0]) / 2.0,
		y=(front[1] + rear[1]) / 2.0,
		length=length,
		width=width,
		heading=math.atan2(dy, dx) if (dx or dy) else None,
		speed=speed,
		acceleration=acceleration,
		link_id=None if link_id == _UNASSIGNED_ID else link_id,
		lane_id=None if lane_id == _UNASSIGNED_ID else lane_id,
	)
