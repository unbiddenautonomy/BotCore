# One ranked grasp from PlanGrasps.

geometry_msgs/PoseStamped pose   # Tool point pose at the grasp.
float32 width                    # Jaw opening needed, in metres.
geometry_msgs/Vector3 approach   # Unit approach direction, in the pose's frame.
float32 score                    # 0..1, higher is better.
