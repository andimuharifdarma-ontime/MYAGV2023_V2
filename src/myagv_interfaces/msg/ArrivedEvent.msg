# Event kedatangan presisi di marker ArUco Petak 1..4 (STOP_AND_INSPECT)
std_msgs/Header header
string mission_id
int32 plot_id             # 1..4
int32 aruco_id            # Identitas mutlak ArUco (1..4)
string fsm_state          # "STOP_AND_INSPECT"
bool ready_for_inspection
