"""
Validator & Payload Builder Kontrak Protokol MQTT Fase 2 (Pure Python, zero ROS dependency).
Mengikuti PRD Fase 2 (prd_protokol_mqtt_jetson_myagv_2023_Fase2.md) + telemetri peta 2x2 live
untuk integrasi Jetson Nano & Dashboard BibitLive.
"""

from collections import OrderedDict
from dataclasses import dataclass, field
import json
import time
from typing import Any, Dict, List, Optional, Tuple


SUPPORTED_SCHEMA_VERSION = "1.0"
VALID_PLOTS = (1, 2, 3, 4)
VALID_MISSION_ACTIONS = frozenset({
    "START_PATROL",
    "GOTO_PLOTS",
    "RETURN_HOME",
    "PAUSE",
    "RESUME",
    "CANCEL_MISSION",
})
VALID_INSPECT_ACTIONS = frozenset({
    "INSPECT_DONE",
    "INSPECT_EXTEND",
    "INSPECT_ABORT",
})
VALID_ESTOP_ACTIONS = frozenset({"STOP", "RESET"})


def now_epoch_ms() -> int:
    return int(time.time() * 1000)


def _is_strict_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


class MsgIdDedupCache:
    """Cache LRU berkapasitas tetap untuk mencegah eksekusi ulang QoS 1 duplicate delivery."""

    def __init__(self, max_size: int = 100):
        self._max_size = max(1, int(max_size))
        self._seen: "OrderedDict[str, float]" = OrderedDict()

    def __len__(self) -> int:
        return len(self._seen)

    def check_and_add(self, msg_id: str) -> bool:
        """
        Kembalikan True jika msg_id adalah duplikat yang sudah pernah dilihat.
        Jika belum, simpan ke cache (evict tertua jika penuh) dan kembalikan False.
        """
        if msg_id in self._seen:
            self._seen.move_to_end(msg_id)
            return True
        self._seen[msg_id] = time.monotonic()
        while len(self._seen) > self._max_size:
            self._seen.popitem(last=False)
        return False


@dataclass
class ValidationResult:
    ok: bool
    ack_status: str  # "ACCEPTED" (valid utk diteruskan), "REJECTED", "IGNORED_DUPLICATE"
    reason: str
    msg_id: str = ""
    data: Dict[str, Any] = field(default_factory=dict)


def _parse_base_command(
    payload_bytes: bytes,
    retained: bool,
    dedup_cache: Optional[MsgIdDedupCache],
) -> Tuple[Optional[Dict[str, Any]], Optional[ValidationResult]]:
    """Validasi awal bersama untuk semua topik cmd/*: anti-retained, JSON, schema_version, msg_id, dedup."""
    raw_msg_id = ""
    parsed: Optional[Dict[str, Any]] = None

    try:
        text = payload_bytes.decode("utf-8") if isinstance(payload_bytes, (bytes, bytearray)) else str(payload_bytes)
        obj = json.loads(text)
        if isinstance(obj, dict):
            parsed = obj
            if isinstance(obj.get("msg_id"), str):
                raw_msg_id = obj["msg_id"].strip()
    except (UnicodeDecodeError, json.JSONDecodeError):
        parsed = None

    # 1. Tolak keras perintah retained pada semua cmd/* (PRD Fase 2 Section 4)
    if retained:
        return None, ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason="retained_command_rejected",
            msg_id=raw_msg_id,
        )

    # 2. Pastikan payload JSON object valid
    if parsed is None:
        return None, ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason="invalid_json_payload",
            msg_id=raw_msg_id,
        )

    # 3. Validasi schema_version & msg_id wajib
    schema_version = str(parsed.get("schema_version", "")).strip()
    if schema_version != SUPPORTED_SCHEMA_VERSION:
        return None, ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason=f"unsupported_schema_version:{schema_version or 'missing'}",
            msg_id=raw_msg_id,
        )

    if not raw_msg_id:
        return None, ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason="missing_msg_id",
            msg_id="",
        )

    # 4. Validasi timestamp wajib ada (epoch ms int/float atau string ISO-8601)
    ts = parsed.get("timestamp")
    if ts is None or isinstance(ts, bool) or not isinstance(ts, (int, float, str)):
        return None, ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason="invalid_or_missing_timestamp",
            msg_id=raw_msg_id,
        )

    # 5. Deduplikasi QoS 1
    if dedup_cache is not None and dedup_cache.check_and_add(raw_msg_id):
        return None, ValidationResult(
            ok=False,
            ack_status="IGNORED_DUPLICATE",
            reason="duplicate_msg_id",
            msg_id=raw_msg_id,
        )

    return parsed, None


def validate_cmd_mission(
    payload_bytes: bytes,
    retained: bool = False,
    dedup_cache: Optional[MsgIdDedupCache] = None,
) -> ValidationResult:
    parsed, err = _parse_base_command(payload_bytes, retained, dedup_cache)
    if err is not None:
        return err
    assert parsed is not None

    msg_id = parsed["msg_id"].strip()
    action = str(parsed.get("action", "")).strip().upper()
    if action not in VALID_MISSION_ACTIONS:
        return ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason=f"invalid_mission_action:{action or 'missing'}",
            msg_id=msg_id,
        )

    mission_id = str(parsed.get("mission_id", "")).strip()

    raw_plots = parsed.get("plots", None)
    plots: List[int] = []
    if action == "GOTO_PLOTS":
        if not isinstance(raw_plots, list) or len(raw_plots) == 0:
            return ValidationResult(
                ok=False,
                ack_status="REJECTED",
                reason="goto_plots_requires_non_empty_plots",
                msg_id=msg_id,
            )
        for p in raw_plots:
            if not _is_strict_int(p) or p not in VALID_PLOTS:
                return ValidationResult(
                    ok=False,
                    ack_status="REJECTED",
                    reason=f"invalid_plot_id:{p}",
                    msg_id=msg_id,
                )
            plots.append(int(p))
    elif action == "START_PATROL":
        if raw_plots is None:
            plots = [1, 2, 3, 4]
        else:
            if not isinstance(raw_plots, list) or len(raw_plots) == 0:
                return ValidationResult(
                    ok=False,
                    ack_status="REJECTED",
                    reason="invalid_patrol_plots",
                    msg_id=msg_id,
                )
            for p in raw_plots:
                if not _is_strict_int(p) or p not in VALID_PLOTS:
                    return ValidationResult(
                        ok=False,
                        ack_status="REJECTED",
                        reason=f"invalid_plot_id:{p}",
                        msg_id=msg_id,
                    )
                plots.append(int(p))

    raw_timeout = parsed.get("inspect_timeout_sec", 0)
    if raw_timeout is None:
        inspect_timeout_sec = 0
    elif _is_strict_int(raw_timeout) and raw_timeout >= 0:
        inspect_timeout_sec = int(raw_timeout)
    else:
        return ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason="invalid_inspect_timeout_sec",
            msg_id=msg_id,
        )

    return ValidationResult(
        ok=True,
        ack_status="ACCEPTED",
        reason="valid",
        msg_id=msg_id,
        data={
            "msg_id": msg_id,
            "mission_id": mission_id,
            "action": action,
            "plots": plots,
            "inspect_timeout_sec": inspect_timeout_sec,
        },
    )


def validate_cmd_inspect(
    payload_bytes: bytes,
    retained: bool = False,
    dedup_cache: Optional[MsgIdDedupCache] = None,
) -> ValidationResult:
    parsed, err = _parse_base_command(payload_bytes, retained, dedup_cache)
    if err is not None:
        return err
    assert parsed is not None

    msg_id = parsed["msg_id"].strip()
    action = str(parsed.get("action", "")).strip().upper()
    if action not in VALID_INSPECT_ACTIONS:
        return ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason=f"invalid_inspect_action:{action or 'missing'}",
            msg_id=msg_id,
        )

    mission_id = str(parsed.get("mission_id", "")).strip()
    if not mission_id:
        return ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason="missing_mission_id",
            msg_id=msg_id,
        )

    plot_id = parsed.get("plot_id")
    if not _is_strict_int(plot_id) or plot_id not in VALID_PLOTS:
        return ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason=f"invalid_plot_id:{plot_id}",
            msg_id=msg_id,
        )

    raw_extend = parsed.get("extend_sec", 0)
    if raw_extend is None:
        extend_sec = 0
    elif _is_strict_int(raw_extend) and raw_extend >= 0:
        extend_sec = int(raw_extend)
    else:
        return ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason="invalid_extend_sec",
            msg_id=msg_id,
        )

    return ValidationResult(
        ok=True,
        ack_status="ACCEPTED",
        reason="valid",
        msg_id=msg_id,
        data={
            "msg_id": msg_id,
            "mission_id": mission_id,
            "plot_id": int(plot_id),
            "action": action,
            "extend_sec": extend_sec,
        },
    )


def validate_cmd_estop(
    payload_bytes: bytes,
    retained: bool = False,
    dedup_cache: Optional[MsgIdDedupCache] = None,
) -> ValidationResult:
    parsed, err = _parse_base_command(payload_bytes, retained, dedup_cache)
    if err is not None:
        return err
    assert parsed is not None

    msg_id = parsed["msg_id"].strip()
    action = str(parsed.get("action", "")).strip().upper()
    if action not in VALID_ESTOP_ACTIONS:
        return ValidationResult(
            ok=False,
            ack_status="REJECTED",
            reason=f"invalid_estop_action:{action or 'missing'}",
            msg_id=msg_id,
        )

    reason = str(parsed.get("reason", "REMOTE_ESTOP")).strip() or "REMOTE_ESTOP"
    return ValidationResult(
        ok=True,
        ack_status="ACCEPTED",
        reason="valid",
        msg_id=msg_id,
        data={
            "msg_id": msg_id,
            "action": action,
            "reason": reason,
        },
    )


# ----------------------------------------------------------------------
# Outbound MQTT Payload Builders (Pi 4 -> Jetson Nano / BibitLive)
# ----------------------------------------------------------------------

def build_online_payload(
    robot_id: str,
    screenhouse_id: int,
    online: bool,
    reason: Optional[str] = None,
    timestamp_ms: Optional[int] = None,
) -> Dict[str, Any]:
    payload: Dict[str, Any] = {
        "schema_version": SUPPORTED_SCHEMA_VERSION,
        "status": "ONLINE" if online else "OFFLINE",
        "online": bool(online),
        "robot_id": robot_id,
        "agv_id": robot_id,
        "screenhouse_id": int(screenhouse_id),
        "timestamp": now_epoch_ms() if timestamp_ms is None else int(timestamp_ms),
    }
    if reason:
        payload["reason"] = reason
    return payload


def build_state_payload(
    robot_id: str,
    screenhouse_id: int,
    *,
    fsm_state: str,
    mission_id: str,
    mission_status: str,
    current_plot: int,
    target_plot: int,
    remaining_plots: List[int],
    current_node: int,
    current_heading: str,
    planned_route: List[int],
    returning_home: bool,
    last_aruco_id: int,
    last_marker_type: str,
    error_code: str,
    online: bool = True,
    timestamp_ms: Optional[int] = None,
) -> Dict[str, Any]:
    return {
        "schema_version": SUPPORTED_SCHEMA_VERSION,
        "timestamp": now_epoch_ms() if timestamp_ms is None else int(timestamp_ms),
        "screenhouse_id": int(screenhouse_id),
        "robot_id": robot_id,
        "agv_id": robot_id,
        "online": bool(online),
        "fsm_state": fsm_state,
        "mission_id": mission_id,
        "mission_status": mission_status,
        "current_plot": int(current_plot),
        "target_plot": int(target_plot),
        "remaining_plots": [int(p) for p in remaining_plots],
        "current_node": int(current_node),
        "current_heading": str(current_heading),
        "planned_route": [int(n) for n in planned_route],
        "returning_home": bool(returning_home),
        "last_aruco_id": int(last_aruco_id),
        "last_marker_type": str(last_marker_type),
        "error_code": str(error_code),
    }


def build_arrived_payload(
    robot_id: str,
    screenhouse_id: int,
    *,
    msg_id: str,
    mission_id: str,
    plot_id: int,
    aruco_id: int,
    fsm_state: str = "STOP_AND_INSPECT",
    ready_for_inspection: bool = True,
    timestamp_ms: Optional[int] = None,
) -> Dict[str, Any]:
    return {
        "schema_version": SUPPORTED_SCHEMA_VERSION,
        "msg_id": msg_id,
        "timestamp": now_epoch_ms() if timestamp_ms is None else int(timestamp_ms),
        "screenhouse_id": int(screenhouse_id),
        "robot_id": robot_id,
        "agv_id": robot_id,
        "mission_id": mission_id,
        "event": "ARRIVED_AT_PLOT",
        "plot_id": int(plot_id),
        "aruco_id": int(aruco_id),
        "fsm_state": fsm_state,
        "ready_for_inspection": bool(ready_for_inspection),
    }


def build_ack_payload(
    robot_id: str,
    screenhouse_id: int,
    *,
    ref_msg_id: str,
    topic_suffix: str,
    status: str,
    reason: str,
    fsm_state: str,
    timestamp_ms: Optional[int] = None,
) -> Dict[str, Any]:
    return {
        "schema_version": SUPPORTED_SCHEMA_VERSION,
        "timestamp": now_epoch_ms() if timestamp_ms is None else int(timestamp_ms),
        "screenhouse_id": int(screenhouse_id),
        "robot_id": robot_id,
        "agv_id": robot_id,
        "ref_msg_id": ref_msg_id,
        "topic": topic_suffix,
        "status": status,
        "reason": reason,
        "fsm_state": fsm_state,
    }


def build_heartbeat_payload(
    robot_id: str,
    screenhouse_id: int,
    *,
    uptime_sec: int,
    fsm_state: str,
    cpu_percent: float,
    cpu_temp_c: float,
    vision_fps: float,
    line_detected: bool,
    line_error_x: float,
    last_aruco_id: int,
    current_node: int,
    current_heading: str,
    timestamp_ms: Optional[int] = None,
) -> Dict[str, Any]:
    return {
        "schema_version": SUPPORTED_SCHEMA_VERSION,
        "timestamp": now_epoch_ms() if timestamp_ms is None else int(timestamp_ms),
        "screenhouse_id": int(screenhouse_id),
        "robot_id": robot_id,
        "agv_id": robot_id,
        "uptime_sec": int(uptime_sec),
        "fsm_state": fsm_state,
        "cpu_percent": round(float(cpu_percent), 1),
        "cpu_temp_c": round(float(cpu_temp_c), 1),
        "vision_fps": round(float(vision_fps), 1),
        "line_detected": bool(line_detected),
        "line_error_x": round(float(line_error_x), 3),
        "last_aruco_id": int(last_aruco_id),
        "current_node": int(current_node),
        "current_heading": str(current_heading),
    }
