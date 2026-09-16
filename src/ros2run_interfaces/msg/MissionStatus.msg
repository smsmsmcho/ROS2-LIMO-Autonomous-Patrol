std_msgs/Header header

uint8 IDLE=0
uint8 RUNNING=1
uint8 PAUSED=2
uint8 COMPLETED=3
uint8 FAILED=4
uint8 CANCELLED=5

uint8 NONE=0
uint8 STARTED=1
uint8 COMPLETED_EVENT=2
uint8 FAILED_EVENT=3
uint8 CANCELLED_EVENT=4
uint8 PAUSED_EVENT=5
uint8 RESUMED_EVENT=6
uint8 LOST_OBJECT_DETECTED_EVENT = 7

uint8 state
uint8 event

# NONE
# PATROL
# DOCKING
# RETURN_START

string mission_type
string route_id

int32 current_waypoint_index
int32 total_waypoints

string detail_message
