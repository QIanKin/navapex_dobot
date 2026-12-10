uint8 READY=0
uint8 FAILED=1
uint8 WAITING_FOR_POSE=2

std_msgs/Header header
string plan_id
uint8 status
string detail
RouteSegment[] segments
