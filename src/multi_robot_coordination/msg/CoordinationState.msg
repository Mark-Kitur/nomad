# Availability of this robot's coordinator
uint8 ACTIVE=0
uint8 COMMUNICATION_LOST=1
uint8 RECOVERY_PENDING=2
uint8 UNAVAILABLE=3
uint8 RECOVERING=4
uint8 SOLO=5

# Direction of travel through an entrance
uint8 ENTERING=0
uint8 EXITING=1
uint8 DIRECTION_UNKNOWN=2

string robot_id
string current_area

float64 x
float64 y
float64 yaw

# This robot's own request that is still being negotiated with the peer
string requested_area
uint32 requested_request_id
uint32 requested_epoch

# Highest request_id of this robot's requests that ended WITHOUT becoming
# a reservation (denied, yielded to the peer, timed out, or aborted).
# The gateway uses it to know it must wait and retry.
uint32 ended_request_id

# This robot's OWN confirmed reservation. It never describes the peer's.
string reserved_area
uint32 request_id
uint32 reservation_epoch
uint8 reservation_direction
bool has_reservation

# Entrance this robot is holding or has granted for the PEER's request.
# Used by the peer to detect and clear stale holds.
string peer_reserved_area
uint32 peer_reserved_request_id
uint32 peer_reserved_epoch

bool is_waiting
bool is_moving

uint8 availability_status

builtin_interfaces/Time last_update

# Route plan: the shared entrances this robot's current mission will still
# use, in route order (a door is removed once the robot has passed it).
# plan_distances is the route distance from where the robot was when it
# planned, so both robots can rank their claim on a door without talking.
# plan_id == 0 means no plan.
uint32 plan_id
builtin_interfaces/Time plan_time
string[] plan_areas
uint8[] plan_directions
float64[] plan_distances
