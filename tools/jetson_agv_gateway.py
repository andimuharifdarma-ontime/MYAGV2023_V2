#!/usr/bin/env python3
"""
Jetson Nano AGV Companion Gateway (siap pakai saat Jetson Nano tersedia).
Menjembatani dua broker MQTT secara aman:
  1. Lokal (Ethernet eth0, myAGV Pi 4):  screenhouse/agv/myagv_01/...
  2. Server BibitLive (Wi-Fi/Internet):  screenhouse/<screenhouse_id>/agv/myagv_01/...

Keunggulan:
  - Sink Node WSN (sensor NPK & katup irigasi) sama sekali tidak disentuh.
  - myAGV Pi 4 tetap beroperasi di LAN Ethernet eth0 tanpa beban TLS/cloud.
  - Tersedia hook `on_arrived_for_ai_inspection()` untuk modul AI kamera Jetson nanti.

Contoh jalankan di Jetson Nano:
  python3 tools/jetson_agv_gateway.py \
      --local-host 127.0.0.1 \
      --upstream-host <IP_SERVER_BIBITLIVE> \
      --screenhouse-id 1 \
      --agv-id myagv_01
"""

import argparse
import json
import signal
import sys
import time

import paho.mqtt.client as mqtt


def make_client(client_id: str) -> mqtt.Client:
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    return mqtt.Client(client_id=client_id)


def main() -> None:
    parser = argparse.ArgumentParser(description="Jetson Nano AGV MQTT Gateway (eth0 <-> BibitLive)")
    parser.add_argument("--local-host", default="127.0.0.1", help="Broker Mosquitto lokal di Jetson (eth0)")
    parser.add_argument("--local-port", type=int, default=1883)
    parser.add_argument("--upstream-host", required=True, help="Broker Mosquitto server BibitLive")
    parser.add_argument("--upstream-port", type=int, default=1883)
    parser.add_argument("--upstream-user", default="")
    parser.add_argument("--upstream-pass", default="")
    parser.add_argument("--screenhouse-id", type=int, default=1)
    parser.add_argument("--agv-id", default="myagv_01")
    args = parser.parse_args()

    local_prefix = f"screenhouse/agv/{args.agv_id}"
    upstream_prefix = f"screenhouse/{args.screenhouse_id}/agv/{args.agv_id}"

    local_client = make_client(f"jetson_gw_local_{args.agv_id}")
    upstream_client = make_client(f"jetson_gw_up_{args.screenhouse_id}_{args.agv_id}")
    if args.upstream_user:
        upstream_client.username_pw_set(args.upstream_user, args.upstream_pass)

    # 1) Lokal (Pi 4 -> Jetson) diteruskan ke Upstream (BibitLive)
    def on_local_connect(c, userdata, flags, reason_code, properties=None):
        print(f"[LOCAL] Connected to {args.local_host}:{args.local_port}")
        c.subscribe([
            (f"{local_prefix}/status/online", 1),
            (f"{local_prefix}/status/state", 1),
            (f"{local_prefix}/status/ack", 1),
            (f"{local_prefix}/event/arrived", 1),
            (f"{local_prefix}/status/heartbeat", 0),
        ])

    def on_local_message(c, userdata, msg):
        suffix = msg.topic[len(local_prefix) + 1:]
        target_topic = f"{upstream_prefix}/{suffix}"
        retain = suffix in ("status/online", "status/state")
        qos = 0 if suffix == "status/heartbeat" else 1
        upstream_client.publish(target_topic, payload=msg.payload, qos=qos, retain=retain)

        # Hook siap pakai untuk modul AI kamera Jetson saat robot tiba di rak (plot 1..4)
        if suffix == "event/arrived":
            try:
                evt = json.loads(msg.payload.decode("utf-8"))
                print(
                    f"[AI-HOOK] Robot tiba di Rak {evt.get('plot_id')} "
                    f"(mission={evt.get('mission_id')}) — siap jalankan inspeksi kamera Jetson."
                )
            except Exception:
                pass

    # 2) Upstream (BibitLive -> Jetson) diteruskan ke Lokal (Pi 4)
    def on_upstream_connect(c, userdata, flags, reason_code, properties=None):
        print(f"[UPSTREAM] Connected to {args.upstream_host}:{args.upstream_port}")
        c.subscribe([
            (f"{upstream_prefix}/cmd/mission", 1),
            (f"{upstream_prefix}/cmd/inspect", 1),
            (f"{upstream_prefix}/cmd/estop", 1),
        ])

    def on_upstream_message(c, userdata, msg):
        if getattr(msg, "retain", False):
            print(f"[UPSTREAM] Abaikan perintah retained pada {msg.topic}")
            return
        suffix = msg.topic[len(upstream_prefix) + 1:]
        target_topic = f"{local_prefix}/{suffix}"
        local_client.publish(target_topic, payload=msg.payload, qos=1, retain=False)
        print(f"[FWD] {msg.topic} -> {target_topic}")

    local_client.on_connect = on_local_connect
    local_client.on_message = on_local_message
    upstream_client.on_connect = on_upstream_connect
    upstream_client.on_message = on_upstream_message

    local_client.reconnect_delay_set(min_delay=1, max_delay=15)
    upstream_client.reconnect_delay_set(min_delay=1, max_delay=15)

    local_client.connect_async(args.local_host, args.local_port, keepalive=10)
    upstream_client.connect_async(args.upstream_host, args.upstream_port, keepalive=15)
    local_client.loop_start()
    upstream_client.loop_start()

    running = True

    def stop_handler(sig, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)

    print(f"[GATEWAY] Active: {local_prefix}/* <-> {upstream_prefix}/*")
    try:
        while running:
            time.sleep(0.5)
    finally:
        local_client.disconnect()
        upstream_client.disconnect()
        local_client.loop_stop()
        upstream_client.loop_stop()
        print("[GATEWAY] Stopped cleanly.")


if __name__ == "__main__":
    sys.exit(main())
