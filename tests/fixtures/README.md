# Test fixtures

## Synthetic (committed as code)

`tests/support/synthetic.py` generates platoons from a Wiedemann 99 follower with known CC0-CC9
(`W99Truth`), reproducible from an integer seed, as a `TrajectorySet` or a `.trj` (`write_trj`).
This is the ground truth for the C005 recovery test. The follower is a simplified W99 (regime
structure and parameter meanings kept, not every PTV refinement).

## Real TraTrac data (not committed)

No real clip is checked in: the available `cruce_ema.trj` (17 MB) has no confirmed licence or
publication clearance, and TraTrac's Parquet is image-space pixels that VisCo does not read.
Raw drone footage is never committed.

To get a small real fixture locally:

    python scripts/slice_real_trj.py ~/Downloads/cruce_ema.trj /tmp/cruce_ema_small.trj 300

Origin: TraTrac output for the "cruce_ema" intersection clip, provided by the project owner.
Licence status: **unconfirmed**; get clearance from the data owner before committing any slice.
