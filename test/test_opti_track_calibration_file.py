"""The OptiTrack calibration file: atomic writes, the backup, and the relay's rules.

The relay (III-Drone-Core) reads the same file with its own parser; the format
written here is the one its tests read (opti_track_calibration_file_test.cpp).
"""

from __future__ import annotations

import os
from pathlib import Path

import pytest

from iii_drone_runtime import opti_track_calibration_file as calibration_file
from iii_drone_runtime.opti_track_calibration_file import (
    CalibrationFileError,
    StoredCalibration,
    calibration_file_path,
    configured_rigid_body_id,
    load_calibration,
    parse_calibration,
    read_calibration,
    render_calibration,
    write_calibration,
)


def _calibration(yaw=88.47, rigid_body_id=10, **values):
    return StoredCalibration(
        rigid_body_id=rigid_body_id,
        roll_deg=1.1,
        pitch_deg=-0.2,
        yaw_deg=yaw,
        source="calibration",
        calibrated_at="2026-12-07T10:11:12+00:00",
        session_id="calibration-3-1765100000",
        residual_deg=1.4,
        uncertainty_deg=0.26,
        delay_ms=10.0,
        **values,
    )


def test_the_path_is_the_relays():
    assert calibration_file_path({"III_OPTI_TRACK_CALIBRATION_FILE": "/r/cal.yaml", "CONFIG_BASE_DIR": "/c"}) == Path(
        "/r/cal.yaml"
    )
    assert calibration_file_path({"CONFIG_BASE_DIR": "/home/iii/.config/iii_drone/"}) == Path(
        "/home/iii/.config/iii_drone/opti_track/calibration.yaml"
    )
    assert calibration_file_path({"HOME": "/home/iii"}) == Path("/home/iii/.config/opti_track/calibration.yaml")
    assert configured_rigid_body_id({"III_OPTI_TRACK_RIGID_BODY_ID": " 10 "}) == 10
    assert configured_rigid_body_id({"III_OPTI_TRACK_RIGID_BODY_ID": "ten"}) is None
    assert configured_rigid_body_id({}) is None


def test_the_text_is_flat_and_reads_back():
    text = render_calibration(_calibration(note='a "quoted" note\nwith a newline'))
    lines = [line for line in text.splitlines() if not line.startswith("#")]
    assert lines[:5] == [
        'schema: "iii.opti-track-calibration/v1"',
        "rigid_body_id: 10",
        "body_alignment_roll_deg: 1.100000",
        "body_alignment_pitch_deg: -0.200000",
        "body_alignment_yaw_deg: 88.470000",
    ]
    assert all(": " in line and not line.startswith(" ") for line in lines)
    parsed = parse_calibration(text)
    assert parsed.note == 'a "quoted" note with a newline'
    assert parsed.yaw_deg == 88.47 and parsed.session_id == "calibration-3-1765100000"


@pytest.mark.parametrize(
    ("text", "expected"),
    [
        ("", "no schema"),
        ("schema: other/v2\n", "schema is other/v2"),
        ('schema: "iii.opti-track-calibration/v1"\nrigid_body_id: -1\n', "rigid_body_id must be an integer >= 0"),
        ('schema: "iii.opti-track-calibration/v1"\nrigid_body_id: true\n', "rigid_body_id must be an integer >= 0"),
        (
            'schema: "iii.opti-track-calibration/v1"\nrigid_body_id: 10\nbody_alignment_roll_deg: 0\n'
            "body_alignment_pitch_deg: 91\nbody_alignment_yaw_deg: 0\n",
            "body_alignment_pitch_deg must be in [-90, 90] deg",
        ),
        (
            'schema: "iii.opti-track-calibration/v1"\nrigid_body_id: 10\nbody_alignment_roll_deg: .nan\n'
            "body_alignment_pitch_deg: 0\nbody_alignment_yaw_deg: 0\n",
            "body_alignment_roll_deg must be a finite number",
        ),
        ('schema: "iii.opti-track-calibration/v1"\nnested:\n  a: 1\n', "not a flat calibration file"),
        ('schema: "iii.opti-track-calib', "not YAML"),
    ],
)
def test_an_invalid_text_is_refused(text, expected):
    with pytest.raises(CalibrationFileError, match=expected.replace("[", r"\[").replace("]", r"\]")):
        parse_calibration(text)


def test_a_write_is_atomic_and_keeps_the_previous_valid_file_as_the_backup(tmp_path, monkeypatch):
    path = tmp_path / "opti_track" / "calibration.yaml"
    synced = []
    real_fsync = os.fsync
    monkeypatch.setattr(calibration_file.os, "fsync", lambda descriptor: (synced.append(descriptor), real_fsync(descriptor)))

    write_calibration(path, _calibration(yaw=88.0))
    assert read_calibration(path).yaw_deg == 88.0
    assert not Path(f"{path}.bak").exists()
    assert len(synced) == 2  # the file and its directory
    assert oct(path.stat().st_mode & 0o777) == "0o644"

    write_calibration(path, _calibration(yaw=89.0))
    assert read_calibration(path).yaw_deg == 89.0
    assert read_calibration(Path(f"{path}.bak")).yaw_deg == 88.0
    # Nothing is left behind but the file and its backup.
    assert sorted(item.name for item in path.parent.iterdir()) == ["calibration.yaml", "calibration.yaml.bak"]


def test_a_failed_write_leaves_the_file_as_it_was(tmp_path, monkeypatch):
    path = tmp_path / "calibration.yaml"
    write_calibration(path, _calibration(yaw=88.0))
    before = path.read_bytes()

    def refuse(source, target):
        raise OSError("disk full")

    monkeypatch.setattr(calibration_file.os, "replace", refuse)
    with pytest.raises(OSError, match="disk full"):
        write_calibration(path, _calibration(yaw=95.0))
    assert path.read_bytes() == before
    assert sorted(item.name for item in tmp_path.iterdir()) == ["calibration.yaml"]


def test_a_corrupt_file_is_not_backed_up_over_the_last_valid_one(tmp_path):
    path = tmp_path / "calibration.yaml"
    write_calibration(path, _calibration(yaw=88.0))
    write_calibration(path, _calibration(yaw=89.0))  # backup: 88
    path.write_text('schema: "iii.opti-track-calib')  # torn
    write_calibration(path, _calibration(yaw=90.0))
    assert read_calibration(path).yaw_deg == 90.0
    assert read_calibration(Path(f"{path}.bak")).yaw_deg == 88.0


def test_loading_follows_the_relays_rules(tmp_path):
    path = tmp_path / "calibration.yaml"
    backup = Path(f"{path}.bak")

    missing = load_calibration(path, 10)
    assert not missing.calibrated and f"no calibration file at {path}" in missing.reason

    write_calibration(path, _calibration(yaw=88.0))
    assert load_calibration(path, 10).calibration.yaw_deg == 88.0
    other = load_calibration(path, 7)
    assert not other.calibrated
    assert "is for rigid body 10, the relay is configured for rigid body 7" in other.reason

    # A corrupt file falls back to a valid backup of the same rigid body.
    write_calibration(path, _calibration(yaw=89.0))
    path.write_text("not: a calibration\n")
    recovered = load_calibration(path, 10)
    assert recovered.calibrated and recovered.from_backup
    assert recovered.calibration.yaw_deg == 88.0
    assert f"using the previous calibration in {backup}" in recovered.reason
    assert not load_calibration(path, 7).calibrated

    # A removed file is withdrawn, whatever the backup holds.
    path.unlink()
    assert not load_calibration(path, 10).calibrated


def test_a_link_is_never_written_through(tmp_path):
    target = tmp_path / "elsewhere.yaml"
    target.write_text("keep")
    path = tmp_path / "calibration.yaml"
    path.symlink_to(target)
    with pytest.raises(CalibrationFileError, match="is a link"):
        write_calibration(path, _calibration())
    assert target.read_text() == "keep"
