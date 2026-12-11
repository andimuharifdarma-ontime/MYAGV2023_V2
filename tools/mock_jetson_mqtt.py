#!/usr/bin/env python3
"""
Mock Jetson Nano MQTT Controller — untuk menguji Fase 2 (myagv_mqtt_bridge) tanpa Jetson fisik.
Mendukung mode interaktif (patrol, goto, home, inspect_done, estop, reset, dup, retained)
dan mode monitor live seluruh topik status/event dari Pi 4.

Contoh pakai:
  python3 tools/mock_jetson_mqtt.py --host 127.0.0.1 --prefix screenhouse/agv/myagv_01
"""

import argparse
import json
import sys
import time

import paho.mqtt.client as mqtt


def make_client(client_id: str) -> mqtt.Client:
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    return mqtt.Client(client_id=client_id)


def now_ms() -> int:
    return int(time.time() * 1000)


def main() -> None:
    parser = argparse.ArgumentParser(description="Mock Jetson Nano MQTT client untuk uji myAGV Fase 2")
    parser.add_argument("--host", default="127.0.0.1", help="Host broker MQTT (default 127.0.0.1)")
    parser.add_argument("--port", type=int, default=1883, help="Port broker MQTT (default 1883)")
    parser.add_argument("--prefix", default="screenhouse/agv/myagv_01", help="Prefix topik MQTT")
    parser.add_argument("--auto-inspect-sec", type=float, default=0.0, help="Jika > 0, otomatis kirim INSPECT_DONE setelah N detik saat event/arrived")
    args = parser.parse_args()

    prefix = args.prefix.rstrip("/")
    seq = {"n": 0}
    last_sent = {"topic": None, "payload": None}

    client = make_client(f"mock_jetson_{now_ms()}")

    def next_msg_id() -> str:
        seq["n"] += 1
        return f"mock-{now_ms()}-{seq['n']:04d}"

    def send(topic_suffix: str, payload: dict, retain: bool = False) -> None:
        full_topic = f"{prefix}/{topic_suffix}"
        raw = json.dumps(payload)
        last_sent["topic"] = full_topic
        last_sent["payload"] = raw
        client.publish(full_topic, payload=raw, qos=1, retain=retain)
        print(f"  [TX] {full_topic} (retain={retain}): {raw}")

    def on_connect(c, userdata, flags, reason_code, properties=None):
        print(f"[CONNECTED] {args.host}:{args.port} (rc={reason_code})")
        c.subscribe([
            (f"{prefix}/status/online", 1),
            (f"{prefix}/status/state", 1),
            (f"{prefix}/status/ack", 1),
            (f"{prefix}/event/arrived", 1),
            (f"{prefix}/status/heartbeat", 0),
        ])

    def on_message(c, userdata, msg):
        try:
            data = json.loads(msg.payload.decode("utf-8"))
        except Exception:
            data = msg.payload
        short = msg.topic.replace(prefix + "/", "")
        if short == "status/heartbeat":
            if isinstance(data, dict):
                print(
                    f"  [HB] state={data.get('fsm_state')} node={data.get('current_node')}({data.get('current_heading')}) "
                    f"cpu={data.get('cpu_percent')}% temp={data.get('cpu_temp_c')}C fps={data.get('vision_fps')} line={data.get('line_detected')}"
                )
            return
        print(f"  [RX] {short}: {json.dumps(data)}")
        if short == "event/arrived" and args.auto_inspect_sec > 0 and isinstance(data, dict):
            print(f"  [AUTO] Menunggu {args.auto_inspect_sec}s lalu kirim INSPECT_DONE untuk plot {data.get('plot_id')}...")
            time.sleep(args.auto_inspect_sec)
            send("cmd/inspect", {
                "schema_version": "1.0",
                "msg_id": next_msg_id(),
                "timestamp": now_ms(),
                "mission_id": data.get("mission_id", ""),
                "plot_id": int(data.get("plot_id", 1)),
                "action": "INSPECT_DONE",
                "extend_sec": 0,
            })

    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(args.host, args.port, keepalive=15)
    client.loop_start()

    print("\nPerintah tersedia:")
    print("  patrol                -> START_PATROL [1,2,3,4]")
    print("  goto 2 [4 ...]        -> GOTO_PLOTS")
    print("  home                  -> RETURN_HOME")
    print("  pause | resume | cancel")
    print("  done <mission> <plot> -> INSPECT_DONE")
    print("  estop [reason]        -> ESTOP STOP")
    print("  reset                 -> ESTOP RESET")
    print("  dup                   -> Kirim ulang pesan terakhir (uji IGNORED_DUPLICATE)")
    print("  retained              -> Kirim cmd/mission dengan retain=True (uji REJECTED)")
    print("  quit\n")

    try:
        while True:
            line = input("mock-jetson> ").strip()
            if not line:
                continue
            parts = line.split()
            cmd = parts[0].lower()

            if cmd in ("quit", "exit", "q"):
                break
            if cmd == "patrol":
                send("cmd/mission", {
                    "schema_version": "1.0",
                    "msg_id": next_msg_id(),
                    "timestamp": now_ms(),
                    "mission_id": f"patrol-{now_ms()}",
                    "action": "START_PATROL",
                    "plots": [1, 2, 3, 4],
                    "inspect_timeout_sec": 60,
                })
            elif cmd == "goto" and len(parts) >= 2:
                plots = [int(x) for x in parts[1:]]
                send("cmd/mission", {
                    "schema_version": "1.0",
                    "msg_id": next_msg_id(),
                    "timestamp": now_ms(),
                    "mission_id": f"goto-{now_ms()}",
                    "action": "GOTO_PLOTS",
                    "plots": plots,
                    "inspect_timeout_sec": 60,
                })
            elif cmd == "home":
                send("cmd/mission", {
                    "schema_version": "1.0",
                    "msg_id": next_msg_id(),
                    "timestamp": now_ms(),
                    "mission_id": f"home-{now_ms()}",
                    "action": "RETURN_HOME",
                })
            elif cmd in ("pause", "resume", "cancel"):
                action_map = {"pause": "PAUSE", "resume": "RESUME", "cancel": "CANCEL_MISSION"}
                send("cmd/mission", {
                    "schema_version": "1.0",
                    "msg_id": next_msg_id(),
                    "timestamp": now_ms(),
                    "mission_id": "",
                    "action": action_map[cmd],
                })
            elif cmd == "done" and len(parts) >= 3:
                send("cmd/inspect", {
                    "schema_version": "1.0",
                    "msg_id": next_msg_id(),
                    "timestamp": now_ms(),
                    "mission_id": parts[1],
                    "plot_id": int(parts[2]),
                    "action": "INSPECT_DONE",
                    "extend_sec": 0,
                })
            elif cmd == "estop":
                reason = " ".join(parts[1:]) if len(parts) > 1 else "REMOTE_ESTOP"
                send("cmd/estop", {
                    "schema_version": "1.0",
                    "msg_id": next_msg_id(),
                    "timestamp": now_ms(),
                    "action": "STOP",
                    "reason": reason,
                })
            elif cmd == "reset":
                send("cmd/estop", {
                    "schema_version": "1.0",
                    "msg_id": next_msg_id(),
                    "timestamp": now_ms(),
                    "action": "RESET",
                    "reason": "manual_reset",
                })
            elif cmd == "dup":
                if not last_sent["topic"]:
                    print("  Belum ada pesan yang dikirim.")
                else:
                    client.publish(last_sent["topic"], payload=last_sent["payload"], qos=1, retain=False)
                    print(f"  [TX-DUP] {last_sent['topic']}: {last_sent['payload']}")
            elif cmd == "retained":
                send("cmd/mission", {
                    "schema_version": "1.0",
                    "msg_id": next_msg_id(),
                    "timestamp": now_ms(),
                    "mission_id": "retained-test",
                    "action": "START_PATROL",
                }, retain=True)
            else:
                print("  Perintah tidak dikenali.")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        client.disconnect()
        client.loop_stop()


if __name__ == "__main__":
    sys.exit(main())
