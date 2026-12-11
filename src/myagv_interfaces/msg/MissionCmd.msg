# Perintah misi internal dari mqtt_bridge_node / CLI ke mission_fsm_node
std_msgs/Header header
string msg_id
string mission_id
string action             # "START_PATROL", "GOTO_PLOTS", "RETURN_HOME", "PAUSE", "RESUME", "CANCEL_MISSION"
int32[] plots             # Daftar target petak/tray valid (1..4)
int32 inspect_timeout_sec # Timeout tunggu INSPECT_DONE (detik, 0 = gunakan default YAML)
