# Status terkini mission_fsm_node untuk monitoring, peta 2x2 live, & MQTT status/state
std_msgs/Header header
string fsm_state          # "IDLE", "LANE_FOLLOWING", "PAUSED", "INTERSECTION_TURN", "STOP_AND_INSPECT", "EMERGENCY_STOP"
string mission_id
string mission_status     # "IDLE", "RUNNING", "PAUSED", "WAITING_RETURN_HOME", "RETURNING_HOME", "COMPLETED", "CANCELLED", "FAULT"
int32 current_plot        # 0 jika tidak berada di petak; 1..4 jika di petak aktif
int32 target_plot         # Target petak/tray aktif (1..4), 0 jika Home atau IDLE
int32[] remaining_plots
int32 current_node        # Node posisi robot di peta 2x2 (0, 1..4, 10..18)
string current_heading    # Arah hadap logis robot: "N", "S", "E", "W"
int32[] planned_route     # Rute Dijkstra aktif (urutan ID node, mis. [0, 17, 14, 15, 2])
bool returning_home       # True saat sedang dalam perjalanan pulang ke Home ID 0
int32 last_aruco_id       # -1 jika belum membaca marker
string last_marker_type   # "NONE", "HOME_BASE", "PLOT_STOP", "INTERSECTION", "HARD_STOP"
string error_code         # "NONE", "LINE_DEVIATION_CRITICAL", "LINE_LOST_TIMEOUT", "HARD_STOP_MARKER", dll.
string ref_msg_id         # Opsional: referensi msg_id terakhir untuk status/ack
string ack_status         # "", "ACCEPTED", "REJECTED", "IGNORED_DUPLICATE"
string ack_reason
