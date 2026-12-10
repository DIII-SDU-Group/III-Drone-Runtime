"""Read a runtime profile's living parameter sets from this host's disk.

The configuration server serves only the profile it runs, and only while the
system runs. ``iii config`` on a ground computer also needs the living sets of
the other profile of a parameter family (real and opti_track share the real
tracked default) and of a stopped system, so this module reads them straight
from the living tree. It only reads: no file, selector or server state is
changed.

The tree is the one ``iii_drone_configuration.schema_utils`` resolves:
``$III_CONFIGURATION_STATE_ROOT``, else ``$CONFIG_BASE_DIR/iii_drone`` (default
``~/.config/iii_drone``). Each runtime profile's selector scope is its own
name (the installed contract enforces this canonical mapping).
"""

from __future__ import annotations

import hashlib
import os
from pathlib import Path, PurePosixPath
from typing import Mapping

import yaml

from iii_drone_contracts import ConfigurationLivingSet
from iii_drone_contracts.configuration import LIVING_SET_RUNTIME_PROFILES

DEFAULT_SET = "tracked/default.yaml"
SELECTOR_FIELD = "active_parameter_set"
# The configuration server refuses larger parameter files as well.
MAX_SET_BYTES = 8 * 1024 * 1024


class LivingSetError(ValueError):
    """The request names no readable living set."""


class LivingSetMissing(LivingSetError):
    """The named set does not exist."""


def living_root(environment: Mapping[str, str] = os.environ) -> Path:
    explicit = environment.get("III_CONFIGURATION_STATE_ROOT")
    if explicit:
        return Path(explicit).expanduser().absolute()
    base = Path(environment.get("CONFIG_BASE_DIR") or "~/.config").expanduser()
    return (base / "iii_drone").absolute()


def host_profile(environment: Mapping[str, str] = os.environ) -> str | None:
    """The runtime profile this host runs (its provisioned or selected one)."""

    return environment.get("III_SYSTEM_PROFILE") or environment.get("III_RUNTIME_API_PROFILE") or None


def _reference(value: str) -> str:
    text = value.strip()
    candidate = PurePosixPath(text)
    if (
        not text
        or candidate.is_absolute()
        or any(part in {"", ".", ".."} for part in candidate.parts)
        or candidate.suffix not in {".yaml", ".yml"}
    ):
        raise LivingSetError(f"not a parameter set reference: {value!r}")
    if len(candidate.parts) == 1:
        # A bare name is a snapshot, as the configuration server reads it.
        candidate = PurePosixPath("snapshots") / candidate
    return candidate.as_posix()


def _active(root: Path, scope: str) -> str:
    selector = root / "profiles" / f"{scope}.yaml"
    if selector.is_symlink():
        raise LivingSetError(f"the {scope} selector is a link")
    if not selector.is_file():
        return DEFAULT_SET
    try:
        document = yaml.safe_load(selector.read_text(encoding="utf-8")) or {}
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise LivingSetError(f"the {scope} selector cannot be read: {exc}") from None
    reference = document.get(SELECTOR_FIELD) if isinstance(document, dict) else None
    if not isinstance(reference, str) or not reference:
        raise LivingSetError(f"the {scope} selector names no active set")
    return _reference(reference)


def _sets(base: Path) -> list[str]:
    if not base.is_dir() or base.is_symlink():
        return []
    return sorted(
        path.relative_to(base).as_posix()
        for path in base.rglob("*")
        if path.suffix in {".yaml", ".yml"}
        and not path.name.startswith(".")
        and path.is_file()
        and not path.is_symlink()
    )


def read_living_set(
    runtime_profile: str | None,
    reference: str | None = None,
    *,
    environment: Mapping[str, str] = os.environ,
) -> ConfigurationLivingSet:
    """The profile's active set (or the named one) with its content and SHA-256."""

    profile = runtime_profile or host_profile(environment)
    if profile not in LIVING_SET_RUNTIME_PROFILES:
        raise LivingSetError(
            f"unknown runtime profile {profile!r}; use one of {', '.join(LIVING_SET_RUNTIME_PROFILES)}"
        )
    root = living_root(environment)
    base = root / "parameter_sets" / profile
    active = _active(root, profile)
    chosen = _reference(reference) if reference else active
    sets = _sets(base)
    path = base / PurePosixPath(chosen)
    common = {
        "runtime_profile": profile,
        "host_profile": host_profile(environment),
        "active_set": active,
        "sets": sets,
        "reference": chosen,
    }
    if not path.exists() and not path.is_symlink():
        if reference:
            raise LivingSetMissing(f"{profile} has no parameter set {chosen}")
        return ConfigurationLivingSet(
            **common,
            exists=False,
            detail=f"{profile} has no living parameter set on this host yet",
        )
    try:
        resolved = path.resolve(strict=True)
        inside = resolved.is_relative_to(base.resolve(strict=True))
    except OSError as exc:
        raise LivingSetError(f"{profile} set {chosen} cannot be resolved: {exc}") from None
    if path.is_symlink() or not inside or not resolved.is_file():
        raise LivingSetError(f"{profile} set {chosen} is a link or not a regular file")
    data = resolved.read_bytes()
    if len(data) > MAX_SET_BYTES:
        raise LivingSetError(f"{profile} set {chosen} exceeds {MAX_SET_BYTES} bytes")
    try:
        content = data.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise LivingSetError(f"{profile} set {chosen} is not UTF-8: {exc}") from None
    return ConfigurationLivingSet(
        **common,
        exists=True,
        content=content,
        content_sha256=hashlib.sha256(data).hexdigest(),
    )
