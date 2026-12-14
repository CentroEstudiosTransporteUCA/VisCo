"""Placeholder command-line entry point (`visco`); real subcommands land in later stories."""

import typer

from visco import __version__

app = typer.Typer(help="Derive a Vissim (Wiedemann 99) configuration from TraTrac trajectories.")


@app.callback(invoke_without_command=True)
def main(
	version: bool = typer.Option(False, "--version", help="Print the version and exit."),
) -> None:
	if version:
		typer.echo(__version__)
		raise typer.Exit
