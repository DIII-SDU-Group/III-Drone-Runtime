"""Runtime-side cache for typed mission mode status."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
from typing import Callable

from iii_drone_contracts import InspectionStartEligibility, MissionDomainState, MissionIntentStatus, MissionModeRegistryEntry, MissionSpecificationIdentity
from iii_drone_contracts.envelopes import Freshness, SourceAvailability

from ..ros_sampling import create_batched_subscription


MISSION_STATUS_TOPIC = "/mission/status"


INSPECTION_START_MODE = "inspection_demo"

# How long a selection the executor confirmed in its reply is read as the
# active one while /mission/status still carries the earlier mission.
SELECTION_CONFIRM_WITHIN = timedelta(seconds=3)
_SELECTION_FIELDS = (
    "active_catalog_id",
    "catalog_hash",
    "active_entry_hash",
    "active_specification_asset_id",
    "active_behavior_tree_asset_ids",
)


class _SelectionOverlay:
    """The latest status message with the selection identity of a confirmed select."""

    def __init__(self, message, selection: dict):
        self._message = message
        self._selection = selection

    def __getattr__(self, name):
        if name in self._selection:
            return self._selection[name]
        return getattr(self._message, name)


class MissionStatusCache:
    def __init__(
        self,
        *,
        topic: str = MISSION_STATUS_TOPIC,
        stale_after: timedelta = timedelta(seconds=2),
        clock: Callable[[], datetime] | None = None,
        capability_reasons: Callable[[list[str]], list[str]] | None = None,
    ):
        self.topic = topic
        # Why the entities of missing capabilities are down, from the
        # supervision health (SupervisionHealthCache.capability_reasons).
        self._capability_reasons = capability_reasons
        self.stale_after = stale_after
        self._clock = clock or (lambda: datetime.now(timezone.utc))
        self._latest_message = None
        self._last_received_at: datetime | None = None
        self._unavailable_reason = "mission status topic has not been received"
        self._system_running = False
        self._intent_effect_seen: set[str] = set()
        # A select the executor confirmed in its reply, until a status message
        # carries it (or SELECTION_CONFIRM_WITHIN passes).
        self._selection: dict | None = None
        self._selection_at: datetime | None = None

    def set_system_running(self, running: bool) -> None:
        self._system_running = running

    def set_capability_reasons(self, provider: Callable[[list[str]], list[str]] | None) -> None:
        self._capability_reasons = provider

    def _supervision_reasons(self, capabilities: list[str]) -> list[str]:
        provider = getattr(self, "_capability_reasons", None)
        if provider is None:
            return []
        try:
            return list(provider(capabilities))
        except Exception:  # the status never fails on the explanation
            return []  # silent: the status stands without the explanation

    def subscribe(self, node):
        try:
            from iii_drone_interfaces.msg import MissionModeStatus
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        except Exception as exc:
            self._unavailable_reason = f"MissionModeStatus message unavailable: {exc}"
            return None
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        return create_batched_subscription(node, MissionModeStatus, self.topic, self.handle_message, qos)

    def note_selection(self, result: dict) -> None:
        """A mission select the executor confirmed: the next reads show it at once.

        The select reply and the executor's /mission/status message reach the
        API separately; right after a successful select the cached status
        could still name the earlier mission (W7 final 5.5). Until a status
        message carries this selection, or SELECTION_CONFIRM_WITHIN passes and
        the messages stand, reads show the selected mission's identity.
        """
        self._selection = {
            "active_catalog_id": str(result["active_catalog_id"]),
            "catalog_hash": str(result.get("active_catalog_hash", "")),
            "active_entry_hash": str(result.get("active_entry_hash", "")),
            "active_specification_asset_id": str(result.get("active_specification_asset_id", "")),
            "active_behavior_tree_asset_ids": list(result.get("active_behavior_tree_asset_ids", [])),
        }
        self._selection_at = self._clock()

    def _confirmed_selection(self) -> dict | None:
        if self._selection is None:
            return None
        if self._selection_at is None or self._clock() - self._selection_at > SELECTION_CONFIRM_WITHIN:
            self._selection = None
            return None
        return self._selection

    def _message_with_selection(self, message):
        selection = self._confirmed_selection()
        return message if selection is None or message is None else _SelectionOverlay(message, selection)

    def handle_message(self, message) -> None:
        selection = self._selection
        if selection is not None and all(
            (list(getattr(message, field, [])) if field == "active_behavior_tree_asset_ids"
             else str(getattr(message, field, ""))) == selection[field]
            for field in _SELECTION_FIELDS
        ):
            self._selection = None  # the status confirms it
        self._latest_message = message
        self._last_received_at = self._clock()
        self._unavailable_reason = None

    def mode_id(self, mode_key: str) -> int | None:
        message = self._latest_message
        if message is None or self._is_stale():
            return None
        for mode in getattr(message, "modes", []):
            if getattr(mode, "mode_key", "") != mode_key or not getattr(mode, "mode_id_valid", False):
                continue
            try:
                return int(getattr(mode, "mode_id"))
            except (AttributeError, TypeError, ValueError):  # silent: not a valid value; the fallback stands in
                return None
        return None

    def active_mode_key(self) -> str | None:
        """The fresh mission mode that is active or runs its tree (a cable mode
        first), for the read-only cable hold (``api.cable_hold``)."""
        message = self._latest_message
        if message is None or self._is_stale():
            return None
        from .cable_hold import active_mission_mode

        return active_mission_mode(getattr(message, "modes", None) or ())

    def mission_mode_id(self) -> int | None:
        message = self._latest_message
        if message is None:
            return None
        return self.mode_id(getattr(message, "owned_mode", ""))

    def registered_mode_ids(self) -> frozenset[int]:
        """Fresh mission mode identities, including autonomous cycle children."""
        message = self._latest_message
        if message is None or self._is_stale():
            return frozenset()
        ids = set()
        for mode in getattr(message, "modes", []):
            if not (
                getattr(mode, "mode_key", "")
                and getattr(mode, "registered", False)
                and getattr(mode, "mode_id_valid", False)
            ):
                continue
            try:
                ids.add(int(getattr(mode, "mode_id")))
            except (AttributeError, TypeError, ValueError):
                continue
        return frozenset(ids)

    def state(self) -> MissionDomainState:
        message = self._message_with_selection(self._latest_message)
        if message is None:
            return MissionDomainState(
                source_label="mission_status",
                freshness=Freshness.UNKNOWN,
                source_availability=SourceAvailability.UNAVAILABLE,
                degraded_reason=self._unavailable_reason,
                mission_state="unknown",
                required_modes_registered=False,
            )

        source_timestamp = _message_timestamp(message) or self._last_received_at
        stale = self._is_stale()
        freshness = Freshness.STALE if stale else Freshness.FRESH
        degraded_reasons = list(getattr(message, "degraded_reasons", []))
        if stale:
            degraded_reasons.append("mission mode registry is stale")
        modes = self._mode_registry(message, freshness)
        inspection_eligibility = self._inspection_start_eligibility(message, freshness)
        specification = self._specification_identity(message)
        intents = self._intent_statuses(message, modes)
        activation_rejections = []
        if not self._system_running:
            activation_rejections.append("system is not running")
        if stale:
            activation_rejections.append("mission mode registry is stale")
        if not getattr(message, "required_modes_registered", False):
            activation_rejections.append("required mission modes are not registered")
        if getattr(message, "degraded", False):
            activation_rejections.extend(degraded_reasons)
        # The selected mission needs a capability (payload, perception,
        # overview) whose entities are not active: the executor refuses it,
        # so the GUI start is refused here with the same reason.
        missing_capabilities = list(getattr(message, "missing_capabilities", []) or [])
        if missing_capabilities:
            reason = (
                getattr(message, "capability_reason", "")
                or "the selected mission needs " + ", ".join(missing_capabilities) + ", which is not active"
            )
            # The true reason from supervision: which entity is down and
            # whether it is being recovered (2026-12-08: the camera).
            supervision = self._supervision_reasons(missing_capabilities)
            if supervision:
                reason += "; supervision: " + "; ".join(supervision)
            activation_rejections.append(reason)
        if not specification.catalog_ready:
            activation_rejections.append("installed mission catalog is not ready")
        if specification.catalog_ready and (not specification.catalog_hash or not specification.entry_hash):
            activation_rejections.append("mission catalog or active entry identity is unavailable")
        # The corridor start geometry gates the Inspection mode only; a mission
        # without it (the OptiTrack missions) has no powerline to start beside.
        if (
            getattr(message, "owned_mode", "") == INSPECTION_START_MODE
            and inspection_eligibility is not None
            and not inspection_eligibility.eligible
        ):
            activation_rejections.extend(inspection_eligibility.failure_reasons)

        latest = {
            "active_catalog_id": getattr(message, "active_catalog_id", ""),
            "catalog_hash": getattr(message, "catalog_hash", ""),
            "default_catalog_id": getattr(message, "default_catalog_id", ""),
            "temporary_override": getattr(message, "temporary_override", False),
            "selection_source": specification.selection_source,
            "selection_note": specification.selection_note,
            "last_selection_refusal": specification.last_selection_refusal,
            "mission_active": getattr(message, "mission_active", False),
            # The last Mission Exit: PX4 took command away from the mission
            # (operator mode change, stick override or failsafe); the GUI
            # shows why a mission ended.
            "exit_reason": str(getattr(message, "exit_reason", "")) or None,
            "exit_at": (
                stamp.isoformat()
                if (stamp := _stamp_datetime(getattr(message, "exit_stamp", None))) is not None
                and str(getattr(message, "exit_reason", ""))
                else None
            ),
            # The last cancelled mission start: PX4 left III Mission (the RC
            # switch's Mission position) during its hold; no mission started.
            "start_cancelled_at": (
                stamp.isoformat()
                if (stamp := _stamp_datetime(getattr(message, "start_cancelled_stamp", None))) is not None
                else None
            ),
            "start_cancelled_mission_id": str(getattr(message, "start_cancelled_mission_id", "") or "") or None,
            "start_cancelled_elapsed_s": round(float(getattr(message, "start_cancelled_elapsed_s", 0.0) or 0.0), 2),
            "start_cancelled_px4_nav_state": int(getattr(message, "start_cancelled_px4_nav_state", 255)),
            "mission_state_label": getattr(message, "mission_state_label", "unknown"),
            "required_modes": list(getattr(message, "required_modes", [])),
            "registered_modes": list(getattr(message, "registered_modes", [])),
            "owned_mode": getattr(message, "owned_mode", ""),
            "mode_id": self.mission_mode_id(),
            "mode_registry_count": len(modes),
            "control_owner": getattr(message, "control_owner", ""),
            "ready": getattr(message, "ready", False),
            "degraded": getattr(message, "degraded", False),
            "degraded_reasons": degraded_reasons,
            "required_capabilities": list(getattr(message, "required_capabilities", []) or []),
            "missing_capabilities": missing_capabilities,
            "activation_allowed": not activation_rejections,
            "activation_rejections": activation_rejections,
            "inspection_start_eligibility": (
                inspection_eligibility.model_dump(mode="json")
                if inspection_eligibility is not None
                else None
            ),
            "specification": specification.model_dump(mode="json"),
            "intents": [intent.model_dump(mode="json") for intent in intents],
        }
        return MissionDomainState(
            source_label="mission_status",
            source_timestamp=source_timestamp,
            freshness=freshness,
            source_availability=(
                SourceAvailability.DEGRADED
                if stale or getattr(message, "degraded", False)
                else SourceAvailability.AVAILABLE
            ),
            degraded_reason="; ".join(degraded_reasons) if degraded_reasons else None,
            latest=latest,
            active_spec_id=getattr(message, "active_catalog_id", None) or None,
            mission_state=getattr(message, "mission_state_label", "unknown"),
            required_modes_registered=getattr(message, "required_modes_registered", False),
            modes=modes,
            inspection_start_eligibility=inspection_eligibility,
            specification=specification,
            intents=intents,
        )

    def _intent_statuses(self, message, modes: list[MissionModeRegistryEntry]) -> list[MissionIntentStatus]:
        active_mode = next((mode.mode_key for mode in modes if mode.active), "")
        successful_modes = {mode.mode_key for mode in modes if mode.tree_finished and mode.tree_success is True}
        labels = {
            "trigger_recharge_now": "Recharge now",
            "stay_on_cable": "Stay on cable",
            "interrupt_recharging_now": "Leave cable now",
            "opti_track.proceed": "Proceed",
        }
        statuses: list[MissionIntentStatus] = []
        for value in getattr(message, "intents", []):
            key = str(getattr(value, "intent_key", ""))
            if not key:
                continue
            lifecycle = str(getattr(value, "lifecycle", "cleared"))
            enabled = bool(getattr(value, "value", False))
            if lifecycle not in {"rejected", "timed_out"}:
                if not enabled:
                    lifecycle = "cleared"
                    self._intent_effect_seen.discard(key)
                elif key == "trigger_recharge_now" and active_mode in {"reach_cable", "cable_charging", "leave_cable"}:
                    lifecycle = "effect_active"
                    self._intent_effect_seen.add(key)
                elif key == "trigger_recharge_now" and active_mode == "inspection_demo" and (
                    key in self._intent_effect_seen or {"reach_cable", "cable_charging", "leave_cable"}.issubset(successful_modes)
                ):
                    lifecycle = "completed"
                elif key == "stay_on_cable" and active_mode == "cable_charging":
                    lifecycle = "effect_active"
                elif key == "stay_on_cable" and active_mode != "cable_charging" and "cable_charging" in successful_modes:
                    lifecycle = "completed"
                elif key == "interrupt_recharging_now" and active_mode == "leave_cable":
                    lifecycle = "effect_active"
                    self._intent_effect_seen.add(key)
                elif key == "interrupt_recharging_now" and active_mode == "inspection_demo" and (
                    key in self._intent_effect_seen or "leave_cable" in successful_modes
                ):
                    lifecycle = "completed"
                else:
                    lifecycle = "acknowledged_onboard"
            statuses.append(
                MissionIntentStatus(
                    intent_key=key,
                    label=labels.get(key, key.replace("_", " ").title()),
                    service_name=str(getattr(value, "service_name", "")),
                    flag_name=str(getattr(value, "flag_name", "")),
                    value=enabled,
                    sequence_id=int(getattr(value, "sequence_id", 0)),
                    lifecycle=lifecycle,
                    detail=str(getattr(value, "detail", "")) or None,
                    updated_at=_message_timestamp(value),
                )
            )
        return statuses

    def _specification_identity(self, message) -> MissionSpecificationIdentity:
        return MissionSpecificationIdentity(
            catalog_id=str(getattr(message, "active_catalog_id", "")) or None,
            catalog_hash=str(getattr(message, "catalog_hash", "")) or None,
            entry_hash=str(getattr(message, "active_entry_hash", "")) or None,
            specification_asset_id=(
                str(getattr(message, "active_specification_asset_id", "")) or None
            ),
            behavior_tree_asset_ids=list(
                getattr(message, "active_behavior_tree_asset_ids", [])
            ),
            default_catalog_id=str(getattr(message, "default_catalog_id", "")) or None,
            classification=str(getattr(message, "classification", "unknown")) or "unknown",
            compatible_profiles=list(getattr(message, "compatible_profiles", [])),
            active_profile=str(getattr(message, "configuration_profile", "unknown")) or "unknown",
            temporary_override=bool(getattr(message, "temporary_override", False)),
            experimental=bool(getattr(message, "experimental", False)),
            experimental_warning=str(getattr(message, "experimental_warning", "")) or None,
            catalog_ready=bool(getattr(message, "catalog_ready", False)),
            load_error=str(getattr(message, "catalog_error", "")) or None,
            # The selection is drone state, persisted on the vehicle.
            selection_source=_selection_source(getattr(message, "selection_source", "")),
            selection_note=str(getattr(message, "selection_note", "")) or None,
            selection_persisted=(
                bool(message.selection_persisted) if hasattr(message, "selection_persisted") else None
            ),
            last_selection_refusal=str(getattr(message, "last_selection_refusal", "")) or None,
            last_selection_refusal_at=(
                _stamp_datetime(getattr(message, "last_selection_refusal_stamp", None))
                if str(getattr(message, "last_selection_refusal", ""))
                else None
            ),
        )

    def _is_stale(self) -> bool:
        return self._last_received_at is None or self._clock() - self._last_received_at > self.stale_after

    def _mode_registry(self, message, freshness: Freshness) -> list[MissionModeRegistryEntry]:
        registry: list[MissionModeRegistryEntry] = []
        present_keys: set[str] = set()
        for mode in getattr(message, "modes", []):
            mode_key = str(getattr(mode, "mode_key", ""))
            if not mode_key:
                continue
            present_keys.add(mode_key)
            tree_finished = bool(getattr(mode, "tree_finished", False))
            degraded_reason = str(getattr(mode, "degraded_reason", "")) or None
            if freshness == Freshness.STALE:
                degraded_reason = _join_reasons(degraded_reason, "mission mode status is stale")
            registry.append(
                MissionModeRegistryEntry(
                    mode_key=mode_key,
                    display_name=str(getattr(mode, "display_name", "")) or mode_key,
                    mode_id=(int(getattr(mode, "mode_id")) if getattr(mode, "mode_id_valid", False) else None),
                    registered=bool(getattr(mode, "registered", False)),
                    active=bool(getattr(mode, "active", False)),
                    tree_running=bool(getattr(mode, "tree_running", False)),
                    tree_finished=tree_finished,
                    tree_success=(bool(getattr(mode, "tree_success", False)) if tree_finished else None),
                    source_timestamp=_message_timestamp(mode) or _message_timestamp(message) or self._last_received_at,
                    freshness=freshness,
                    degraded_reason=degraded_reason,
                )
            )

        for mode_key in getattr(message, "required_modes", []):
            if mode_key in present_keys:
                continue
            registry.append(
                MissionModeRegistryEntry(
                    mode_key=mode_key,
                    display_name=mode_key,
                    freshness=Freshness.UNKNOWN,
                    degraded_reason="typed mission mode status is missing",
                )
            )
        return registry

    def _inspection_start_eligibility(
        self,
        message,
        freshness: Freshness,
    ) -> InspectionStartEligibility | None:
        value = getattr(message, "inspection_start_eligibility", None)
        if value is None:
            return None
        reasons = [str(reason) for reason in getattr(value, "failure_reasons", [])]
        if freshness == Freshness.STALE:
            reasons.append("inspection start eligibility is stale")
        point = getattr(value, "ingress_point", None)
        side = str(getattr(value, "side", "unknown"))
        if side not in {"positive", "negative"}:
            side = "unknown"
        ingress_valid = bool(getattr(value, "ingress_point_valid", False))
        return InspectionStartEligibility(
            source_timestamp=_message_timestamp(value) or _message_timestamp(message) or self._last_received_at,
            evaluable=bool(getattr(value, "evaluable", False)),
            eligible=bool(getattr(value, "eligible", False)) and freshness == Freshness.FRESH,
            side=side,
            measured_lateral_clearance_m=_optional_float(value, "measured_lateral_clearance_m"),
            required_lateral_clearance_m=_optional_float(value, "required_lateral_clearance_m"),
            between_pylons=bool(getattr(value, "between_pylons", False)),
            distance_from_start_boundary_m=_optional_float(value, "distance_from_start_boundary_m"),
            distance_to_end_boundary_m=_optional_float(value, "distance_to_end_boundary_m"),
            pylon_span_margin_m=_optional_float(value, "pylon_span_margin_m"),
            ingress_point_valid=ingress_valid,
            ingress_x=_optional_float(point, "x") if ingress_valid else None,
            ingress_y=_optional_float(point, "y") if ingress_valid else None,
            ingress_z=_optional_float(point, "z") if ingress_valid else None,
            failure_reasons=reasons,
            freshness=freshness,
        )


def reconcile_mission_activity(
    state: MissionDomainState,
    *,
    px4_mode: str,
    executor_in_charge: int | None,
) -> MissionDomainState:
    """Correct a reported active mission that PX4 no longer runs.

    The executor stays in charge while it runs PX4's own Land or Takeoff
    inside a mission (nav "land"/"takeoff"), so the nav state alone is not
    evidence that the mission ended. PX4's executor in charge is: 0 means
    the autopilot (a pilot or operator mode switch ended the executor's
    run). The nav state decides only when that is unknown.
    """
    if state.latest.get("mission_active") is not True and state.mission_state != "active":
        return state
    if not px4_mode or px4_mode == "mission":
        return state
    if executor_in_charge is not None:
        if executor_in_charge != 0:
            return state
        reason = f"no PX4 mode executor in charge (nav {px4_mode})"
    else:
        reason = f"PX4 nav state {px4_mode}"
    latest = dict(state.latest)
    latest["reported_mission_active"] = latest.get("mission_active")
    latest["mission_active"] = False
    latest["reconciled_from_px4_nav_state"] = px4_mode
    latest["reconciled_reason"] = reason
    state.latest = latest
    if state.mission_state == "active":
        state.mission_state = "idle"
    return state


_SELECTION_SOURCES = {"default", "selected", "restored", "fallback"}


def _selection_source(value) -> str:
    text = str(value or "")
    return text if text in _SELECTION_SOURCES else "unknown"


def _message_timestamp(message) -> datetime | None:
    return _stamp_datetime(getattr(message, "stamp", None))


def _stamp_datetime(stamp) -> datetime | None:
    if stamp is None:
        return None
    seconds = int(getattr(stamp, "sec", 0))
    nanoseconds = int(getattr(stamp, "nanosec", 0))
    if seconds == 0 and nanoseconds == 0:
        return None
    return datetime.fromtimestamp(seconds + nanoseconds / 1_000_000_000, tz=timezone.utc)


def _join_reasons(first: str | None, second: str) -> str:
    return f"{first}; {second}" if first else second


def _optional_float(value, field: str) -> float | None:
    if value is None:
        return None
    try:
        return float(getattr(value, field))
    except (AttributeError, TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return None
