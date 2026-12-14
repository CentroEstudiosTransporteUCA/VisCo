from typer.testing import CliRunner

import visco
from visco.cli import app


def test_package_is_importable() -> None:
	assert visco.__version__


def test_cli_prints_version() -> None:
	result = CliRunner().invoke(app, ["--version"])
	assert result.exit_code == 0
	assert result.stdout.strip() == visco.__version__
