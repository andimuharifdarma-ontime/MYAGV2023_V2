# Perintah sinkronisasi saat STOP_AND_INSPECT (Fase 2 MQTT)
std_msgs/Header header
string msg_id
string mission_id
int32 plot_id             # Wajib cocok dengan current_plot (1..4)
string action             # "INSPECT_DONE", "INSPECT_EXTEND", "INSPECT_ABORT"
int32 extend_sec          # Tambahan waktu tunggu jika action == "INSPECT_EXTEND"
