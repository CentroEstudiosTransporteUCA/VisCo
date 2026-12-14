# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What VisCo Is

VisCo derives a PTV Vissim (Wiedemann 99) configuration from real vehicle trajectories extracted by TraTrac. It is independent of TraTrac: it reads TraTrac's output and never repairs it, it reports input quality. Its only input is TraTrac's SSAM `.trj` (metric, with speed, acceleration and Link/Lane IDs); TraTrac's Parquet records are image-space pixels with no kinematics and are not read. Repository status: scaffolding only, no domain logic yet.

## Layout

`src/visco/` is organized in onion layers; dependencies point inward only:

- `domain/` — pure value objects and Protocol ports. No I/O, no third-party imports.
- `application/` — use cases and orchestration; depends on `domain/` only.
- `infrastructure/` — adapters (file readers/writers, Vissim output); implements domain ports.
- `cli.py` — Typer entry point (`visco`), the composition root that wires adapters into use cases.

`tests/unit/` mirrors `src/visco/`.

## Commands

| Task | Command |
| --- | --- |
| Install / sync deps | `uv sync` |
| Run all tests | `uv run pytest` |
| Format (tabs, double quotes) | `uv run ruff format .` |
| Lint | `uv run ruff check .` |
| Typecheck (strict mypy) | `uv run mypy` |
| Run the CLI | `uv run visco --help` |

Before reporting a change complete, run `ruff format`, `ruff check`, `mypy` and `pytest`. CI runs the same checks.

## Code Style

Same as TraTrac: Python 3.12, **tabs for indentation** (ruff `indent-style = "tab"`), double quotes, line length 100, strict mypy with fully annotated code.

## Parameter Tier Model (D / C / F)

Every Wiedemann 99 parameter has a tier: `D` is a direct estimate from data distributions, `C` is calibrated through an optimiser, and `F` is the Vissim default kept when the data cannot support an estimate. A `D` parameter whose data-support check fails drops to `F`, and a weak result must never be presented as calibrated.
