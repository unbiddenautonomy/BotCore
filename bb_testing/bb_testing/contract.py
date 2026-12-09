"""
The stack's names in one place, for stubs and contract tests only.

Runtime code never imports this. A component knows its own topic, service and
action names from its launch file. This table exists so that one stub node can
stand in for every server that is not written yet, and one contract test can
check them all. docs/contracts.md is the readable copy.
"""
from collections import namedtuple
import importlib

# name: the fully qualified ROS name
# type_name: the type in bb_interfaces
# package: the package whose thread writes the real server
# stub_code: the SkillCode name the stub answers with
Entry = namedtuple('Entry', ['name', 'type_name', 'package', 'stub_code'])

ACTIONS = (
    Entry('/act/go_to_place', 'GoToPlace', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/stow', 'Stow', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/set_height', 'SetHeight', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/pick', 'Pick', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/place', 'Place', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/tray_transfer', 'TrayTransfer', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/give', 'Give', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/operate_fixture', 'OperateFixture', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/perform', 'Perform', 'bb_skills', 'UNSUPPORTED'),
    Entry('/act/wipe', 'Wipe', 'bb_skills', 'UNSUPPORTED'),
    Entry('/perceive/find_objects', 'FindObjects', 'bb_perception', 'UNSUPPORTED'),
    Entry('/perceive/plan_grasps', 'PlanGrasps', 'bb_perception', 'UNSUPPORTED'),
    Entry('/hmi/ask_user', 'AskUser', 'bb_hmi', 'UNSUPPORTED'),
    Entry('/plan/run_task', 'RunTask', 'bhidu_executive', 'UNSUPPORTED'),
)

SERVICES = (
    Entry('/perceive/get_place', 'GetPlace', 'bb_perception', 'NOT_FOUND'),
    Entry('/perceive/get_fixture', 'GetFixture', 'bb_perception', 'NOT_FOUND'),
    Entry('/perceive/save_fixture', 'SaveFixture', 'bb_perception', 'UNSUPPORTED'),
    Entry('/safety/declare_contact', 'DeclareContact', 'bb_safety', 'UNSUPPORTED'),
)

# Served by the supervisor in bb_safety.
SET_CONTROL_MODE = '/plan/set_control_mode'

# Topics with a custom or contract-fixed type. Standard driver topics keep
# their usual names: /scan, /imu, /odom, /joint_states, /tf.
TOPIC_SAFETY_STATE = '/safety/state'            # bb_interfaces/SafetyState
TOPIC_MOTION_ENABLE = '/safety/motion_enable'   # std_msgs/Bool, 20 Hz
TOPIC_HEARTBEAT = '/safety/heartbeat'           # std_msgs/Empty
TOPIC_MODE = '/plan/mode'                       # bb_interfaces/Mode
TOPIC_TELEOP = '/hmi/teleop'                    # bb_interfaces/TeleopIntent, 50 Hz
TOPIC_SAY = '/hmi/say'                          # std_msgs/String
TOPIC_HEARD = '/hmi/heard'                      # bb_interfaces/Heard
TOPIC_TRAY = '/sense/tray'                      # bb_interfaces/TrayState
TOPIC_BATTERY = '/sense/battery'                # sensor_msgs/BatteryState
TOPIC_RANGERS = '/sense/rangers'                # + /r<row>c<col>, sensor_msgs/Range
TOPIC_PEOPLE = '/perceive/people'               # vision_msgs/Detection3DArray
TOPIC_OBJECTS = '/perceive/objects'             # vision_msgs/Detection3DArray

# The base command chain. Each topic has exactly one publisher.
TOPIC_CMD_TELEOP = '/act/cmd_vel/teleop'        # teleop mapper -> arbiter
TOPIC_CMD_SKILL = '/act/cmd_vel/skill'          # skills -> arbiter
TOPIC_CMD_NAV = '/act/cmd_vel/nav'              # Nav2 -> arbiter
TOPIC_CMD_ARBITRATED = '/act/cmd_vel/arbitrated'  # arbiter -> collision monitor
TOPIC_CMD_SAFE = '/act/cmd_vel/safe'            # collision monitor -> drive controller

MOTION_ENABLE_RATE_HZ = 20.0
MOTION_ENABLE_TIMEOUT_S = 0.2
TELEOP_TIMEOUT_S = 0.1


def action_type(entry):
    """Return the action class for an entry of ACTIONS."""
    return getattr(importlib.import_module('bb_interfaces.action'), entry.type_name)


def service_type(entry):
    """Return the service class for an entry of SERVICES."""
    return getattr(importlib.import_module('bb_interfaces.srv'), entry.type_name)
