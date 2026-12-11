"""Unit tests kontrak MQTT Fase 2 (PRD Section 5, 6, 7 & telemetri peta 2x2 live)."""

import json
import os
import sys

_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from myagv_mqtt_bridge.protocol_validator import (
    MsgIdDedupCache,
    build_ack_payload,
    build_arrived_payload,
    build_heartbeat_payload,
    build_online_payload,
    build_state_payload,
    validate_cmd_estop,
    validate_cmd_inspect,
    validate_cmd_mission,
)


def _encode(obj) -> bytes:
    return json.dumps(obj).encode("utf-8")


def test_reject_retained_commands_on_all_cmd_topics():
    cache = MsgIdDedupCache(max_size=10)
    mission_payload = _encode({
        "schema_version": "1.0",
        "msg_id": "m-ret-1",
        "timestamp": 1795513200000,
        "mission_id": "patrol-1",
        "action": "START_PATROL",
    })
    inspect_payload = _encode({
        "schema_version": "1.0",
        "msg_id": "i-ret-1",
        "timestamp": 1795513200000,
        "mission_id": "patrol-1",
        "plot_id": 1,
        "action": "INSPECT_DONE",
    })
    estop_payload = _encode({
        "schema_version": "1.0",
        "msg_id": "e-ret-1",
        "timestamp": 1795513200000,
        "action": "STOP",
    })

    for fn, raw, expected_id in [
        (validate_cmd_mission, mission_payload, "m-ret-1"),
        (validate_cmd_inspect, inspect_payload, "i-ret-1"),
        (validate_cmd_estop, estop_payload, "e-ret-1"),
    ]:
        res = fn(raw, retained=True, dedup_cache=cache)
        assert not res.ok
        assert res.ack_status == "REJECTED"
        assert res.reason == "retained_command_rejected"
        assert res.msg_id == expected_id
    # Retained command tidak boleh masuk cache dedup
    assert len(cache) == 0


def test_malformed_json_and_missing_fields_never_crash():
    cache = MsgIdDedupCache(max_size=10)
    for bad in [b"", b"{broken json", b"\xff\xfe", b"[]", b"123"]:
        res = validate_cmd_mission(bad, retained=False, dedup_cache=cache)
        assert not res.ok
        assert res.ack_status == "REJECTED"
        assert res.reason == "invalid_json_payload"

    bad_schema = validate_cmd_mission(
        _encode({"schema_version": "2.0", "msg_id": "x1", "timestamp": 1, "action": "START_PATROL"}),
        dedup_cache=cache,
    )
    assert not bad_schema.ok
    assert bad_schema.reason.startswith("unsupported_schema_version")

    no_msgid = validate_cmd_mission(
        _encode({"schema_version": "1.0", "timestamp": 1, "action": "START_PATROL"}),
        dedup_cache=cache,
    )
    assert not no_msgid.ok
    assert no_msgid.reason == "missing_msg_id"


def test_mission_valid_actions_and_plot_validation():
    cache = MsgIdDedupCache(max_size=100)

    # START_PATROL default plots=[1,2,3,4]
    r1 = validate_cmd_mission(
        _encode({
            "schema_version": "1.0",
            "msg_id": "m-1",
            "timestamp": 1795513200000,
            "mission_id": "patrol-01",
            "action": "START_PATROL",
        }),
        dedup_cache=cache,
    )
    assert r1.ok
    assert r1.data["plots"] == [1, 2, 3, 4]

    # GOTO_PLOTS valid
    r2 = validate_cmd_mission(
        _encode({
            "schema_version": "1.0",
            "msg_id": "m-2",
            "timestamp": 1795513201000,
            "mission_id": "goto-2",
            "action": "GOTO_PLOTS",
            "plots": [2, 4],
            "inspect_timeout_sec": 45,
        }),
        dedup_cache=cache,
    )
    assert r2.ok
    assert r2.data["plots"] == [2, 4]
    assert r2.data["inspect_timeout_sec"] == 45

    # RETURN_HOME valid (Point #2)
    r3 = validate_cmd_mission(
        _encode({
            "schema_version": "1.0",
            "msg_id": "m-3",
            "timestamp": 1795513202000,
            "mission_id": "home-1",
            "action": "RETURN_HOME",
        }),
        dedup_cache=cache,
    )
    assert r3.ok
    assert r3.data["action"] == "RETURN_HOME"

    # GOTO_PLOTS dengan plot 0 / 5 / bool / kosong wajib ditolak
    for idx, bad_plots in enumerate([[], [0], [5], [True], ["1"]]):
        rb = validate_cmd_mission(
            _encode({
                "schema_version": "1.0",
                "msg_id": f"m-bad-{idx}",
                "timestamp": 1795513203000,
                "action": "GOTO_PLOTS",
                "plots": bad_plots,
            }),
            dedup_cache=cache,
        )
        assert not rb.ok
        assert rb.ack_status == "REJECTED"


def test_dedup_lru_100_ids():
    cache = MsgIdDedupCache(max_size=100)
    for i in range(100):
        res = validate_cmd_mission(
            _encode({
                "schema_version": "1.0",
                "msg_id": f"id-{i}",
                "timestamp": 1795513200000 + i,
                "action": "PAUSE",
            }),
            dedup_cache=cache,
        )
        assert res.ok

    # Duplicate id-50 harus IGNORED_DUPLICATE
    dup = validate_cmd_mission(
        _encode({
            "schema_version": "1.0",
            "msg_id": "id-50",
            "timestamp": 1795513300000,
            "action": "PAUSE",
        }),
        dedup_cache=cache,
    )
    assert not dup.ok
    assert dup.ack_status == "IGNORED_DUPLICATE"
    assert dup.reason == "duplicate_msg_id"

    # Tambah id-100 -> evict tertua (id-0)
    fresh = validate_cmd_mission(
        _encode({
            "schema_version": "1.0",
            "msg_id": "id-100",
            "timestamp": 1795513301000,
            "action": "RESUME",
        }),
        dedup_cache=cache,
    )
    assert fresh.ok
    assert len(cache) == 100

    # id-0 sudah terevict jadi diterima kembali
    evicted = validate_cmd_mission(
        _encode({
            "schema_version": "1.0",
            "msg_id": "id-0",
            "timestamp": 1795513302000,
            "action": "RESUME",
        }),
        dedup_cache=cache,
    )
    assert evicted.ok


def test_inspect_and_estop_validation():
    cache = MsgIdDedupCache(max_size=100)

    ins_ok = validate_cmd_inspect(
        _encode({
            "schema_version": "1.0",
            "msg_id": "ins-1",
            "timestamp": 1795513245000,
            "mission_id": "patrol-01",
            "plot_id": 2,
            "action": "INSPECT_DONE",
            "extend_sec": 0,
        }),
        dedup_cache=cache,
    )
    assert ins_ok.ok
    assert ins_ok.data["plot_id"] == 2

    # plot_id=0 atau missing mission_id ditolak
    ins_bad = validate_cmd_inspect(
        _encode({
            "schema_version": "1.0",
            "msg_id": "ins-bad-1",
            "timestamp": 1795513246000,
            "mission_id": "patrol-01",
            "plot_id": 0,
            "action": "INSPECT_DONE",
        }),
        dedup_cache=cache,
    )
    assert not ins_bad.ok

    estop_stop = validate_cmd_estop(
        _encode({
            "schema_version": "1.0",
            "msg_id": "es-1",
            "timestamp": 1795513250000,
            "action": "STOP",
            "reason": "operator_manual_override",
        }),
        dedup_cache=cache,
    )
    assert estop_stop.ok
    assert estop_stop.data["action"] == "STOP"
    assert estop_stop.data["reason"] == "operator_manual_override"

    estop_bad = validate_cmd_estop(
        _encode({
            "schema_version": "1.0",
            "msg_id": "es-bad",
            "timestamp": 1795513251000,
            "action": "FORCE_GO",
        }),
        dedup_cache=cache,
    )
    assert not estop_bad.ok


def test_outbound_payload_builders_include_live_map_fields():
    online = build_online_payload("myagv_01", 1, online=True, timestamp_ms=1000)
    assert online["status"] == "ONLINE"
    assert online["screenhouse_id"] == 1

    lwt = build_online_payload("myagv_01", 1, online=False, reason="lwt_unexpected_disconnect", timestamp_ms=2000)
    assert lwt["status"] == "OFFLINE"
    assert lwt["reason"] == "lwt_unexpected_disconnect"

    state = build_state_payload(
        "myagv_01",
        1,
        fsm_state="LANE_FOLLOWING",
        mission_id="m-01",
        mission_status="RUNNING",
        current_plot=0,
        target_plot=2,
        remaining_plots=[2],
        current_node=14,
        current_heading="E",
        planned_route=[0, 17, 14, 15, 2],
        returning_home=False,
        last_aruco_id=14,
        last_marker_type="INTERSECTION",
        error_code="NONE",
        timestamp_ms=3000,
    )
    assert state["current_node"] == 14
    assert state["current_heading"] == "E"
    assert state["planned_route"] == [0, 17, 14, 15, 2]
    assert state["target_plot"] == 2
    assert state["agv_id"] == "myagv_01"

    arrived = build_arrived_payload(
        "myagv_01", 1, msg_id="a-1", mission_id="m-01", plot_id=2, aruco_id=2, timestamp_ms=4000
    )
    assert arrived["event"] == "ARRIVED_AT_PLOT"
    assert arrived["ready_for_inspection"] is True

    ack = build_ack_payload(
        "myagv_01", 1, ref_msg_id="m-1", topic_suffix="cmd/mission", status="ACCEPTED", reason="mission_started", fsm_state="LANE_FOLLOWING", timestamp_ms=5000
    )
    assert ack["topic"] == "cmd/mission"
    assert ack["ref_msg_id"] == "m-1"

    hb = build_heartbeat_payload(
        "myagv_01",
        1,
        uptime_sec=120,
        fsm_state="LANE_FOLLOWING",
        cpu_percent=12.34,
        cpu_temp_c=45.67,
        vision_fps=16.89,
        line_detected=True,
        line_error_x=-0.0456,
        last_aruco_id=14,
        current_node=14,
        current_heading="E",
        timestamp_ms=6000,
    )
    assert hb["cpu_percent"] == 12.3
    assert hb["cpu_temp_c"] == 45.7
    assert hb["current_node"] == 14
    assert hb["current_heading"] == "E"
