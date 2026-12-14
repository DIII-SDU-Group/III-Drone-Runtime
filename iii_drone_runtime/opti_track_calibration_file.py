"""The OptiTrack pose relay's body-alignment calibration file.

The calibration is host state of the aircraft, not a managed parameter: one
small file, ``$III_OPTI_TRACK_CALIBRATION_FILE``, else
``$CONFIG_BASE_DIR/opti_track/calibration.yaml`` (``CONFIG_BASE_DIR``
defaulting to ``~/.config``). The Runtime API is its only writer: when a
calibration succeeds and when a legacy calibration is imported (and the
OptiTrack rehearsals write their own file). The pose relay (III-Drone-Core,
``opti_track_calibration_file.hpp``) only reads it, at start and on
``/opti_track/pose_relay/calibration/reload``, and forwards nothing to PX4
without a valid calibration of its own rigid body in it.

The file is a flat YAML mapping of scalars, one ``key: value`` per line, so
the relay reads it without a YAML library. A write is atomic: a temporary
file in the same directory, fsync, rename, fsync of the directory. The
previous file, when it is a valid calibration, is kept as ``<file>.bak``
first; the relay falls back to it only when the file itself is unreadable or
invalid, never when the file was removed.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
import math
import os
from pathlib import Path
import tempfile
from typing import Any, Mapping

import yaml

SCHEMA = "iii.opti-track-calibration/v1"
BACKUP_SUFFIX = ".bak"
MAX_BYTES = 64 * 1024
CALIBRATION_FILE_VARIABLE = "III_OPTI_TRACK_CALIBRATION_FILE"
RIGID_BODY_VARIABLE = "III_OPTI_TRACK_RIGID_BODY_ID"
# The relay's limits (Z-Y-X Euler angles in degrees).
ANGLE_LIMITS = {
    "body_alignment_roll_deg": 180.0,
    "body_alignment_pitch_deg": 90.0,
    "body_alignment_yaw_deg": 180.0,
}
RECALIBRATE = "calibrate with iii opti-track calibrate (or the GUI Flight page)"


class CalibrationFileError(ValueError):
    """The text is no valid calibration."""


@dataclass(frozen=True)
class StoredCalibration:
    rigid_body_id: int
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    # How it came about: calibration, legacy-import or rehearsal.
    source: str
    calibrated_at: str | None = None
    session_id: str | None = None
    residual_deg: float | None = None
    uncertainty_deg: float | None = None
    delay_ms: float | None = None
    imported_at: str | None = None
    imported_from: str | None = None
    note: str | None = None

    def alignment_text(self) -> str:
        return f"roll {self.roll_deg:.2f}, pitch {self.pitch_deg:.2f}, yaw {self.yaw_deg:.2f} deg"


@dataclass(frozen=True)
class CalibrationLoad:
    """The calibration of a rigid body, or why there is none (as the relay decides)."""

    calibrated: bool
    calibration: StoredCalibration | None = None
    reason: str = ""
    from_backup: bool = False


def calibration_file_path(environment: Mapping[str, str] = os.environ) -> Path:
    """The file the relay reads, resolved exactly as the relay resolves it."""

    explicit = (environment.get(CALIBRATION_FILE_VARIABLE) or "").strip()
    if explicit:
        return Path(explicit)
    base = (environment.get("CONFIG_BASE_DIR") or "").strip()
    if base:
        return Path(base.rstrip("/") or "/") / "opti_track" / "calibration.yaml"
    home = environment.get("HOME") or str(Path.home())
    return Path(home) / ".config" / "opti_track" / "calibration.yaml"


def configured_rigid_body_id(environment: Mapping[str, str] = os.environ) -> int | None:
    """The host's provisioned rigid-body ID (``III_OPTI_TRACK_RIGID_BODY_ID``), if any."""

    text = (environment.get(RIGID_BODY_VARIABLE) or "").strip()
    try:
        value = int(text)
    except ValueError:  # silent: not a number; no rigid body is configured
        return None
    return value if value >= 0 else None


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise CalibrationFileError(f"{name} must be a finite number")
    return float(value)


def _optional_number(document: Mapping[str, Any], name: str) -> float | None:
    value = document.get(name)
    if value is None:
        return None
    return _finite(value, name)


def _optional_text(document: Mapping[str, Any], name: str) -> str | None:
    value = document.get(name)
    return None if value is None else str(value)


def parse_calibration(text: str) -> StoredCalibration:
    """A valid calibration from a file's text; raises ``CalibrationFileError``."""

    try:
        document = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise CalibrationFileError(f"not YAML: {exc}") from exc
    if not isinstance(document, dict):
        raise CalibrationFileError(f"no schema (expected {SCHEMA})")
    nested = sorted(str(key) for key, value in document.items() if isinstance(value, (dict, list)))
    if nested:
        raise CalibrationFileError(f"not a flat calibration file: {', '.join(nested)}")
    schema = document.get("schema")
    if schema is None:
        raise CalibrationFileError(f"no schema (expected {SCHEMA})")
    if schema != SCHEMA:
        raise CalibrationFileError(f"schema is {schema}, expected {SCHEMA}")
    rigid_body_id = document.get("rigid_body_id")
    if isinstance(rigid_body_id, bool) or not isinstance(rigid_body_id, int) or rigid_body_id < 0:
        raise CalibrationFileError("rigid_body_id must be an integer >= 0")
    angles = {}
    for name, limit in ANGLE_LIMITS.items():
        value = _finite(document.get(name), name)
        if not -limit <= value <= limit:
            raise CalibrationFileError(f"{name} must be in [{-limit:g}, {limit:g}] deg, got {value:g}")
        angles[name] = value
    return StoredCalibration(
        rigid_body_id=rigid_body_id,
        roll_deg=angles["body_alignment_roll_deg"],
        pitch_deg=angles["body_alignment_pitch_deg"],
        yaw_deg=angles["body_alignment_yaw_deg"],
        source=str(document.get("source") or "unknown"),
        calibrated_at=_optional_text(document, "calibrated_at"),
        session_id=_optional_text(document, "session_id"),
        residual_deg=_optional_number(document, "residual_deg"),
        uncertainty_deg=_optional_number(document, "uncertainty_deg"),
        delay_ms=_optional_number(document, "delay_ms"),
        imported_at=_optional_text(document, "imported_at"),
        imported_from=_optional_text(document, "imported_from"),
        note=_optional_text(document, "note"),
    )


def _scalar(value: Any) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise CalibrationFileError("a calibration holds finite numbers only")
        return f"{value:.6f}"
    # A double-quoted string the relay's reader takes: no control characters.
    text = "".join(character if character >= " " else " " for character in str(value))
    return '"' + text.replace("\\", "\\\\").replace('"', '\\"') + '"'


def render_calibration(calibration: StoredCalibration) -> str:
    """The file's text: a comment and one ``key: value`` line per known field."""

    values: dict[str, Any] = {
        "schema": SCHEMA,
        "rigid_body_id": int(calibration.rigid_body_id),
        "body_alignment_roll_deg": float(calibration.roll_deg),
        "body_alignment_pitch_deg": float(calibration.pitch_deg),
        "body_alignment_yaw_deg": float(calibration.yaw_deg),
    }
    for item in fields(StoredCalibration):
        if item.name in {"rigid_body_id", "roll_deg", "pitch_deg", "yaw_deg"}:
            continue
        value = getattr(calibration, item.name)
        if value is not None:
            values[item.name] = float(value) if isinstance(value, int) and not isinstance(value, bool) else value
    lines = [
        "# OptiTrack body-alignment calibration of the pose relay (rotation from the",
        "# rigid body's axes to the flight controller's, Z-Y-X degrees). Written by the",
        "# Runtime API; the relay forwards nothing to PX4 without it.",
    ]
    lines.extend(f"{key}: {_scalar(value)}" for key, value in values.items())
    text = "\n".join(lines) + "\n"
    parse_calibration(text)  # never write what the relay would refuse
    return text


def _read(path: Path) -> str:
    if path.is_symlink() or not path.is_file():
        raise CalibrationFileError("is not a readable regular file")
    if path.stat().st_size > MAX_BYTES:
        raise CalibrationFileError(f"is larger than {MAX_BYTES} bytes")
    try:
        return path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        raise CalibrationFileError(f"cannot be read: {exc}") from exc


def read_calibration(path: Path) -> StoredCalibration:
    """The calibration in one file; raises ``FileNotFoundError`` or ``CalibrationFileError``."""

    if not path.exists() and not path.is_symlink():
        raise FileNotFoundError(str(path))
    return parse_calibration(_read(path))


def load_calibration(path: Path, rigid_body_id: int) -> CalibrationLoad:
    """The calibration of a rigid body exactly as the relay decides it."""

    if not path.exists() and not path.is_symlink():
        return CalibrationLoad(False, reason=f"no calibration file at {path}; {RECALIBRATE}")
    try:
        primary = read_calibration(path)
    except (CalibrationFileError, OSError) as exc:
        problem = str(exc)
        invalid = f"calibration file {path} " + (
            problem if problem.startswith(("is ", "cannot")) else f"is invalid: {problem}"
        )
    else:
        if primary.rigid_body_id != rigid_body_id:
            return CalibrationLoad(
                False,
                reason=(
                    f"the calibration in {path} is for rigid body {primary.rigid_body_id}, the relay is "
                    f"configured for rigid body {rigid_body_id}; {RECALIBRATE}"
                ),
            )
        return CalibrationLoad(True, calibration=primary)
    backup_path = Path(str(path) + BACKUP_SUFFIX)
    try:
        backup = read_calibration(backup_path)
    except FileNotFoundError:  # silent: the reason is returned to the caller
        return CalibrationLoad(False, reason=f"{invalid}; {RECALIBRATE}")
    except (CalibrationFileError, OSError):  # silent: the reason is returned to the caller
        return CalibrationLoad(False, reason=f"{invalid}; the backup {backup_path} is unusable too; {RECALIBRATE}")
    if backup.rigid_body_id != rigid_body_id:
        return CalibrationLoad(
            False,
            reason=f"{invalid}; the backup {backup_path} is for rigid body {backup.rigid_body_id}; {RECALIBRATE}",
        )
    return CalibrationLoad(
        True,
        calibration=backup,
        reason=f"{invalid}; using the previous calibration in {backup_path}",
        from_backup=True,
    )


def _fsync_directory(directory: Path) -> None:
    descriptor = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def _atomic_write(path: Path, data: bytes) -> None:
    descriptor, temporary = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.chmod(temporary, 0o644)
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except FileNotFoundError:  # silent: no temporary file left to remove
            pass
        raise
    _fsync_directory(path.parent)


def write_calibration(path: Path, calibration: StoredCalibration) -> None:
    """Write the calibration atomically, keeping the previous valid file as ``<file>.bak``.

    An invalid previous file is not backed up: the backup keeps the last valid
    calibration. The written file is read back and compared.
    """

    text = render_calibration(calibration)
    if path.is_symlink():
        raise CalibrationFileError(f"{path} is a link; the calibration is written only as a regular file")
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        try:
            previous = _read(path)
            parse_calibration(previous)
        except (CalibrationFileError, OSError):
            previous = None
        if previous is not None:
            _atomic_write(Path(str(path) + BACKUP_SUFFIX), previous.encode("utf-8"))
    _atomic_write(path, text.encode("utf-8"))
    if read_calibration(path) != parse_calibration(text):
        raise CalibrationFileError(f"{path} does not read back as written")
