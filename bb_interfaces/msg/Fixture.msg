# A taught fixture in world memory: a door, drawer, cabinet, switch or the charge dock.
# DRAFT: only the dock is used on the first build. Fields may change until the first real server lands.

string id

uint8 TYPE_DOOR=0
uint8 TYPE_DRAWER=1
uint8 TYPE_CABINET=2
uint8 TYPE_SWITCH=3
uint8 TYPE_DOCK=4
uint8 type

int32 tag_id  # Printed tag on the fixture, or -1 for none.

geometry_msgs/PoseStamped handle_pose

uint8 HANDLE_NONE=0
uint8 HANDLE_LEVER=1
uint8 HANDLE_KNOB=2
uint8 HANDLE_PULL=3
uint8 HANDLE_BUTTON=4
uint8 handle_type

int8 TURN_NONE=0
int8 TURN_CW=1
int8 TURN_CCW=-1
int8 turn_dir

geometry_msgs/PoseStamped hinge_axis  # Origin on the hinge line, z along the axis.
geometry_msgs/PoseStamped park_pose   # Base pose to operate it from.
float32 max_pull_n                    # Force cap while operating it.

uint8 OPENS_PUSH=0
uint8 OPENS_PULL=1
uint8 opens
