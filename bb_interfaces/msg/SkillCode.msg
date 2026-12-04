# Result codes shared by every skill, action and service in the stack.
# Every result starts with `uint8 code` and `string detail`; `code` is one of these.

uint8 SUCCESS=0       # Done, and verified where the skill can check.
uint8 NOT_FOUND=1     # Target object, handle or place not seen.
uint8 UNREACHABLE=2   # No base pose, height or arm path reaches it.
uint8 GRASP_FAILED=3  # Empty gripper, or slip after lift.
uint8 BLOCKED=4       # Force cap reached with no motion, such as a locked door.
uint8 TIMEOUT=5       # Skill budget used up.
uint8 PREEMPTED=6     # Cancelled by a person or by the executive.
uint8 SAFETY_STOP=7   # Motion enable dropped and stayed down for 30 s.
uint8 UNSUPPORTED=8   # This body cannot do it yet, such as SetHeight with no lift.
uint8 FAULT=9         # Driver or hardware error.
