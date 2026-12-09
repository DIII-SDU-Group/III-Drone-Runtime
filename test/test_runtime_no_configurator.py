"""Only managed nodes may use III managed parameters: the node-side
Configurator is forbidden in the Runtime API (an always-on service; a client of the configuration server, which is allowed).
Reading or writing through the configuration server as its client is
allowed (docs/runtime-launch-and-node-graph.md, "Managed parameters")."""

from pathlib import Path
import re

PACKAGE = Path(__file__).resolve().parents[1] / "iii_drone_runtime"
CONFIGURATOR = re.compile(
    r"iii_drone_configuration/configurator\.hpp"
    r"|configuration::Configurator\b"
    r"|\bConfigurator\s*<"
    r"|iii_drone_configuration\.configurator\b"
    r"|from\s+iii_drone_configuration\s+import\s+[^\n]*\bConfigurator\b"
    r"|\bConfigurator\s*\("
)


def test_no_configurator_is_used():
    files = [path for path in PACKAGE.rglob("*.py") if "__pycache__" not in path.parts]
    assert files
    assert [str(path.relative_to(PACKAGE)) for path in files if CONFIGURATOR.search(path.read_text())] == []


def test_the_pattern_catches_a_configurator():
    assert CONFIGURATOR.search("from iii_drone_configuration.configurator import Configurator")
    assert CONFIGURATOR.search("configurator = Configurator(node)")
    assert not CONFIGURATOR.search("from iii_drone_configuration.schema_utils import resolve_schema_file")
