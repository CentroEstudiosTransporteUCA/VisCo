from pathlib import Path

import pytest
from support.synthetic import (
	PlatoonConfig,
	W99Truth,
	follower_acceleration,
	generate_platoon,
	write_trj,
)

from visco.infrastructure.io.trj_reader import TrjTrajectoryReader

_SHORT = PlatoonConfig(vehicles=3, duration_s=30.0)


def test_same_seed_is_identical() -> None:
	a = generate_platoon(7, config=_SHORT)
	b = generate_platoon(7, config=_SHORT)
	assert a.trajectories == b.trajectories


def test_different_seed_differs() -> None:
	a = generate_platoon(1, config=_SHORT)
	b = generate_platoon(2, config=_SHORT)
	assert a.trajectories != b.trajectories


def test_truth_is_carried() -> None:
	truth = W99Truth(cc0=2.0, cc1=1.2)
	assert generate_platoon(1, truth, _SHORT).truth == truth


def test_shape_and_physical_sanity() -> None:
	platoon = generate_platoon(3, config=_SHORT)
	assert platoon.trajectories.vehicle_ids == {1, 2, 3}
	assert len(platoon.trajectories) == 3 * 301
	assert all(o.speed >= 0.0 for o in platoon.trajectories)
	last = {o.vehicle_id: o for o in platoon.trajectories if o.time_s == pytest.approx(30.0)}
	for lead, follower in ((1, 2), (2, 3)):
		gap = last[lead].x - last[follower].x - _SHORT.vehicle_length
		assert gap > 0.0  # no collisions


def test_follower_settles_near_headway_gap() -> None:
	truth = W99Truth()
	platoon = generate_platoon(5, truth, PlatoonConfig(vehicles=2, duration_s=300.0))
	tail = [o for o in platoon.trajectories if o.time_s > 250.0]
	lead = {o.time_s: o for o in tail if o.vehicle_id == 1}
	gaps = [lead[o.time_s].x - o.x - 4.5 for o in tail if o.vehicle_id == 2]
	assert min(gaps) > truth.cc0
	assert max(gaps) < 120.0


@pytest.mark.parametrize(
	("gap", "sign"),
	[(1.6, -1), (500.0, 1)],
)
def test_regimes(gap: float, sign: int) -> None:
	acc = follower_acceleration(
		W99Truth(), speed=10.0, lead_speed=10.0, gap=gap, desired_speed=14.0
	)
	assert acc * sign > 0.0


def test_trj_round_trip(tmp_path: Path) -> None:
	platoon = generate_platoon(9, config=_SHORT)
	path = tmp_path / "synthetic.trj"
	write_trj(platoon.trajectories, path)
	read = TrjTrajectoryReader().read(path)
	assert len(read) == len(platoon.trajectories)
	first, expected = read.observations[0], platoon.trajectories.observations[0]
	assert first.vehicle_id == expected.vehicle_id
	assert first.x == pytest.approx(expected.x, abs=1e-4)
	assert first.speed == pytest.approx(expected.speed, abs=1e-4)
	assert first.link_id == 1
