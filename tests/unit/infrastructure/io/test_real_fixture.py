from pathlib import Path

from visco.infrastructure.io.trj_reader import TrjTrajectoryReader

_CLIP = Path(__file__).parents[3] / "fixtures" / "cruce_ema_small.trj"


def test_real_clip_is_readable() -> None:
	trajectories = TrjTrajectoryReader().read(_CLIP)

	assert len(trajectories) > 0
	assert len(trajectories.vehicle_ids) > 1
	assert all(o.speed >= 0.0 for o in trajectories)
