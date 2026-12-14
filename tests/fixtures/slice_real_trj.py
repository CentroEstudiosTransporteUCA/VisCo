"""Cut the first N timesteps of a real TraTrac ``.trj`` into a small local fixture.

Usage: ``python tests/fixtures/slice_real_trj.py SOURCE.trj OUT.trj [TIMESTEPS]`` (default 300).

The real clips are not committed (see ``tests/fixtures/README.md``); run this against a local copy
to get a small file for manual and opt-in tests. Only SSAM v1.04/v3.0 records are walked, the
input is never modified.
"""

import struct
import sys
from pathlib import Path


def slice_trj(source: Path, target: Path, timesteps: int) -> int:
	data = source.read_bytes()
	order = "<" if data[1] == ord("L") else ">"
	(version,) = struct.unpack_from(f"{order}f", data, 2)
	has_z_option = version > 2.0
	offset = 6 + (1 if has_z_option else 0)
	has_z = has_z_option and data[6] != 0
	offset += struct.calcsize(f"{order}BBfiiii")
	vehicle_size = struct.calcsize(f"{order}BiiBffffffff" + ("ff" if has_z else ""))
	timestep_size = struct.calcsize(f"{order}Bf")
	seen = 0
	while offset < len(data):
		if data[offset] == 2:
			if seen == timesteps:
				break
			seen += 1
			offset += timestep_size
		elif data[offset] == 3:
			offset += vehicle_size
		else:
			raise ValueError(f"unknown record type {data[offset]} at byte {offset}")
	target.write_bytes(data[:offset])
	return seen


if __name__ == "__main__":
	count = int(sys.argv[3]) if len(sys.argv) > 3 else 300
	print(f"wrote {slice_trj(Path(sys.argv[1]), Path(sys.argv[2]), count)} timesteps")
