from itertools import pairwise

import pytest

from visco.application.episodes import segment_episodes
from visco.domain.episodes import EpisodeConfig, EpisodeConfigError, EpisodeType
from visco.domain.trajectory import Observation, TrajectorySet

_DT = 0.5
_CFG = EpisodeConfig()


def _obs(
	vid: int,
	t: float,
	x: float,
	speed: float = 10.0,
	lane: int | None = 1,
	link: int | None = 1,
	y: float = 0.0,
) -> Observation:
	return Observation(vid, t, x, y, 4.0, 2.0, speed, 0.0, 0.0, link, lane)


def _drive(
	vid: int, t0: float, n: int, x0: float = 0.0, speed: float = 10.0, **kw: object
) -> list[Observation]:
	return [_obs(vid, t0 + k * _DT, x0 + speed * k * _DT, speed, **kw) for k in range(n)]  # type: ignore[arg-type]


def _seg(*obs: list[Observation], config: EpisodeConfig = _CFG):  # type: ignore[no-untyped-def]
	return segment_episodes(TrajectorySet(tuple(o for lst in obs for o in lst)), config)


def test_free_flow_when_alone() -> None:
	result = _seg(_drive(1, 0.0, 10))
	assert [(e.type, e.start_s, e.end_s) for e in result.episodes] == [
		(EpisodeType.FREE_FLOW, 0.0, 4.5)
	]


def test_car_following_with_close_leader() -> None:
	result = _seg(_drive(1, 0.0, 10), _drive(2, 0.0, 10, x0=20.0))
	by_vehicle = {e.vehicle_id: e.type for e in result.episodes}
	assert by_vehicle == {1: EpisodeType.CAR_FOLLOWING, 2: EpisodeType.FREE_FLOW}


def test_distant_leader_is_free_flow() -> None:
	result = _seg(_drive(1, 0.0, 10), _drive(2, 0.0, 10, x0=500.0))
	assert {e.type for e in result.episodes} == {EpisodeType.FREE_FLOW}


def test_leader_in_other_lane_is_ignored() -> None:
	result = _seg(_drive(1, 0.0, 10), _drive(2, 0.0, 10, x0=20.0, lane=2))
	assert {e.type for e in result.episodes} == {EpisodeType.FREE_FLOW}


def test_standstill_long_enough() -> None:
	result = _seg(_drive(1, 0.0, 10, speed=0.0))
	assert [e.type for e in result.episodes] == [EpisodeType.STANDSTILL]


def test_short_stop_is_dropped() -> None:
	moving = _drive(1, 0.0, 8)
	stop = [_obs(1, 4.0 + k * _DT, 40.0, 0.0) for k in range(2)]
	after = _drive(1, 5.0, 8, x0=41.0)
	result = _seg(moving, stop, after)
	assert EpisodeType.STANDSTILL not in {e.type for e in result.episodes}
	assert result.counts[EpisodeType.STANDSTILL] == 0


def test_lane_change_overrides_and_splits() -> None:
	before = _drive(1, 0.0, 12, lane=1)
	after = _drive(1, 6.0, 12, x0=60.0, lane=2)
	result = _seg(before, after)
	types = [e.type for e in result.episodes]
	assert types == [EpisodeType.FREE_FLOW, EpisodeType.LANE_CHANGE, EpisodeType.FREE_FLOW]
	lc = result.episodes[1]
	assert (lc.start_s, lc.end_s) == (4.5, 7.0)


def test_episodes_do_not_overlap() -> None:
	result = _seg(_drive(1, 0.0, 12, lane=1), _drive(1, 6.0, 12, x0=60.0, lane=2))
	spans = sorted((e.start_s, e.end_s) for e in result.episodes)
	assert all(a[1] < b[0] for a, b in pairwise(spans))


def test_missing_lane_leaves_moving_samples_unlabelled() -> None:
	result = _seg(_drive(1, 0.0, 10, lane=None, link=None))
	assert result.episodes == ()


def test_missing_lane_still_detects_standstill() -> None:
	result = _seg(_drive(1, 0.0, 10, speed=0.0, lane=None, link=None))
	assert [e.type for e in result.episodes] == [EpisodeType.STANDSTILL]


def test_vehicle_appearing_mid_clip() -> None:
	result = _seg(_drive(1, 0.0, 20), _drive(2, 5.0, 10, x0=30.0))
	late = [e for e in result.episodes if e.vehicle_id == 2]
	assert len(late) > 0
	assert late[0].start_s == 5.0


def test_tracking_gap_splits_episode() -> None:
	result = _seg(_drive(1, 0.0, 8), _drive(1, 10.0, 8, x0=100.0))
	assert [(e.start_s, e.end_s) for e in result.episodes] == [(0.0, 3.5), (10.0, 13.5)]


def test_input_is_not_modified() -> None:
	traj = TrajectorySet(tuple(_drive(1, 0.0, 10)))
	snapshot = traj.observations
	segment_episodes(traj, _CFG)
	assert traj.observations == snapshot


def test_thresholds_are_configurable() -> None:
	result = _seg(_drive(1, 0.0, 10), config=EpisodeConfig(min_free_flow_s=10.0))
	assert result.episodes == ()


def test_counts_report_every_type() -> None:
	result = _seg(_drive(1, 0.0, 10))
	assert result.counts == {
		EpisodeType.FREE_FLOW: 1,
		EpisodeType.CAR_FOLLOWING: 0,
		EpisodeType.STANDSTILL: 0,
		EpisodeType.LANE_CHANGE: 0,
	}


def test_invalid_config_rejected() -> None:
	with pytest.raises(EpisodeConfigError):
		EpisodeConfig(max_following_gap_m=0)
