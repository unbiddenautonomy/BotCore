# bb_skills

Skill action servers, the motion arbiter, and the collision monitor configuration.

Empty for now. `bb_testing/stub_servers` answers UNSUPPORTED for every skill.

| Skill | Name | Arrives with |
|---|---|---|
| GoToPlace | `/act/go_to_place` | base driving |
| SetHeight, Stow | `/act/set_height`, `/act/stow` | arm and lift |
| Pick, Place, TrayTransfer, Give | `/act/pick`, `/act/place`, `/act/tray_transfer`, `/act/give` | perception and picking |
| OperateFixture | `/act/operate_fixture` | door handling |

Every skill is a list of phases. When motion enable drops it stops and holds, when it returns it replans the current phase, and after 30 s without it the skill returns SAFETY_STOP. Each skill declares its expected contact before it touches anything.

The base command chain is fixed, and each topic has exactly one publisher:

```
/act/cmd_vel/teleop  \
/act/cmd_vel/skill    >  arbiter  ->  /act/cmd_vel/arbitrated  ->  collision monitor  ->  /act/cmd_vel/safe  ->  drive controller
/act/cmd_vel/nav     /
```

The arbiter's priority is teleop, then skill, then Nav2, and it outputs zero when motion enable is false or silent.
