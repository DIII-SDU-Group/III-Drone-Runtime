"""GET /cli/configuration/living-set: any profile's living set, read from disk only."""

from __future__ import annotations

import hashlib
from pathlib import Path

import pytest

from iii_drone_runtime.api import configuration_living
from iii_drone_runtime.api.configuration_living import (
    LivingSetError,
    LivingSetMissing,
    read_living_set,
)

DEFAULT = "/**:\n  ros__parameters:\n    /opti_track/pose_relay/body_alignment_roll_deg: 1.25\n"
LAB = "/**:\n  ros__parameters:\n    /opti_track/pose_relay/body_alignment_roll_deg: 2.0\n"


def _tree(root: Path) -> dict[str, str]:
    files = {
        "parameter_sets/opti_track/tracked/default.yaml": DEFAULT,
        "parameter_sets/opti_track/snapshots/lab.yaml": LAB,
        "parameter_sets/real/tracked/default.yaml": DEFAULT.replace("1.25", "0.0"),
        "profiles/opti_track.yaml": "version: 1\nactive_parameter_set: snapshots/lab.yaml\n",
    }
    for relative, text in files.items():
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    return files


def _snapshot(root: Path) -> dict[str, bytes]:
    return {str(p.relative_to(root)): p.read_bytes() for p in sorted(root.rglob("*")) if p.is_file()}


@pytest.fixture
def environment(tmp_path: Path) -> dict[str, str]:
    _tree(tmp_path / "iii_drone")
    return {"CONFIG_BASE_DIR": str(tmp_path), "III_SYSTEM_PROFILE": "real"}


def test_the_active_set_of_another_profile_is_read_with_its_hash(environment, tmp_path):
    before = _snapshot(tmp_path)
    living = read_living_set("opti_track", environment=environment)
    assert living.exists and living.host_profile == "real"
    assert living.active_set == living.reference == "snapshots/lab.yaml"
    assert living.sets == ["snapshots/lab.yaml", "tracked/default.yaml"]
    assert living.content == LAB
    assert living.content_sha256 == hashlib.sha256(LAB.encode()).hexdigest()
    # A named set; a bare name is a snapshot.
    assert read_living_set("opti_track", "tracked/default.yaml", environment=environment).content == DEFAULT
    assert read_living_set("opti_track", "lab.yaml", environment=environment).reference == "snapshots/lab.yaml"
    # The host's own profile without a selector: its tracked default.
    own = read_living_set(None, environment=environment)
    assert own.runtime_profile == "real" and own.reference == "tracked/default.yaml"
    assert _snapshot(tmp_path) == before


def test_missing_unsafe_and_unknown_requests_are_refused(environment, tmp_path):
    empty = read_living_set("hil", environment=environment)
    assert not empty.exists and empty.content is None and empty.sets == []
    with pytest.raises(LivingSetMissing, match="opti_track has no parameter set snapshots/none.yaml"):
        read_living_set("opti_track", "snapshots/none.yaml", environment=environment)
    for reference in ("../real/tracked/default.yaml", "/etc/passwd.yaml", "snapshots/x.txt"):
        with pytest.raises(LivingSetError, match="not a parameter set reference"):
            read_living_set("opti_track", reference, environment=environment)
    with pytest.raises(LivingSetError, match="unknown runtime profile 'lab'"):
        read_living_set("lab", environment=environment)
    link = tmp_path / "iii_drone/parameter_sets/opti_track/snapshots/linked.yaml"
    link.symlink_to(tmp_path / "iii_drone/parameter_sets/real/tracked/default.yaml")
    with pytest.raises(LivingSetError, match="is a link"):
        read_living_set("opti_track", "snapshots/linked.yaml", environment=environment)


def test_the_route_answers_without_a_configuration_server(environment, monkeypatch):
    from test_configuration_api import _client

    from iii_drone_runtime.api.configuration import UnavailableConfigurationServerAdapter

    monkeypatch.setattr(
        configuration_living, "living_root", lambda env=None: Path(environment["CONFIG_BASE_DIR"]) / "iii_drone"
    )
    client = _client(UnavailableConfigurationServerAdapter())
    response = client.get("/cli/configuration/living-set", params={"runtime_profile": "opti_track"})
    assert response.status_code == 200, response.text
    assert response.json()["content"] == LAB
    response = client.get(
        "/cli/configuration/living-set",
        params={"runtime_profile": "opti_track", "reference": "snapshots/none.yaml"},
    )
    assert response.status_code == 404
    response = client.get("/cli/configuration/living-set", params={"runtime_profile": "lab"})
    assert response.status_code == 400
