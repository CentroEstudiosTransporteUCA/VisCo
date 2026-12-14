# Test fixtures

## Synthetic (committed as code)

`tests/support/synthetic.py` generates platoons from a Wiedemann 99 follower with known CC0-CC9
(`W99Truth`), reproducible from an integer seed, as a `TrajectorySet` or a `.trj` (`write_trj`).
This is the ground truth for the C005 recovery test. The follower is a simplified W99 (regime
structure and parameter meanings kept, not every PTV refinement).

## Real TraTrac data

`cruce_ema_small.trj` (140 KB) is the first 300 timesteps of `cruce_ema.trj`, a TraTrac output the
team produced itself, so it is free to use here. It is the only `.trj` in the repository and lives
only in this folder as a test resource. Raw drone footage is never committed.

To regenerate it from the full file:

    python tests/fixtures/slice_real_trj.py ~/Downloads/cruce_ema.trj tests/fixtures/cruce_ema_small.trj 300
