# Panduan Setup Broker MQTT & Jaringan (Jetson Nano / Mode Uji Tanpa Jetson)

Dokumen ini menjelaskan 2 skenario menghubungkan **`myagv_mqtt_bridge`** (Raspberry Pi 4) ke broker Mosquitto MQTT:

---

## Skenario A — Mode Uji Tanpa Jetson Nano (Langsung ke Mosquitto BibitLive / Laptop)

Cocok digunakan selama unit fisik Jetson Nano belum tersedia.

1. Pastikan Mosquitto berjalan di laptop / server BibitLive (port `1883`, misalnya dari `docker compose up -d mqtt` di repo `screenhouse-monitoring`, atau `mosquitto -p 1883`).
2. Pastikan Pi 4 dan laptop berada di jaringan Wi-Fi / LAN yang sama.
3. Jalankan stack Fase 2 di Pi 4 dengan mengarahkan `broker_host` ke IP laptop/server:
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/myagv_v2_ws/install/setup.bash
   ros2 launch myagv_bringup stage2_full_mqtt.launch.py \
     broker_host:=<IP_LAPTOP_ATAU_BIBITLIVE> \
     broker_port:=1883 \
     topic_prefix:=screenhouse/1/agv/myagv_01 \
     screenhouse_id:=1 \
     turn_completion_mode:=TIMED_BENCH_TEST
   ```
4. Untuk uji CLI cepat tanpa dashboard web, jalankan simulator di laptop:
   ```bash
   python3 tools/mock_jetson_mqtt.py --host 127.0.0.1 --prefix screenhouse/1/agv/myagv_01
   ```

---

## Skenario B — Produksi Lapangan (Jetson Nano + Kabel Ethernet `eth0`)

### 1. IP Statis Ethernet `eth0` (Point-to-Point)
- **Jetson Nano (`eth0`):** `192.168.50.1/24` (tanpa default gateway agar Wi-Fi/internet tetap lewat `wlan0`).
- **Raspberry Pi 4 (`eth0`):** `192.168.50.2/24` (tanpa default gateway).

Contoh netplan di Raspberry Pi 4 (`/etc/netplan/60-myagv-eth0.yaml`):
```yaml
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: no
      optional: true
      addresses: [192.168.50.2/24]
```
Terapkan dengan `sudo netplan apply` lalu cek `ping -c 3 192.168.50.1`.

### 2. Setup Mosquitto Broker di Jetson Nano
```bash
sudo apt update && sudo apt install -y mosquitto mosquitto-clients
sudo tee /etc/mosquitto/conf.d/myagv_lan.conf >/dev/null <<'EOF'
listener 1883 0.0.0.0
allow_anonymous true
EOF
sudo systemctl enable --now mosquitto
```

### 3. Jalankan Gateway di Jetson Nano (Jembatan `eth0` ↔ Dashboard BibitLive)
```bash
python3 tools/jetson_agv_gateway.py \
  --local-host 127.0.0.1 \
  --upstream-host <IP_SERVER_BIBITLIVE> \
  --screenhouse-id 1 \
  --agv-id myagv_01
```
Di Raspberry Pi 4, cukup jalankan `ros2 launch myagv_bringup stage2_full_mqtt.launch.py` (default sudah memakai `broker_host:=192.168.50.1` dan `topic_prefix:=screenhouse/agv/myagv_01`).
