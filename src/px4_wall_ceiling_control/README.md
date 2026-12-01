# px4_wall_ceiling_control

Automatic passive test logs: [recording guide](docs/sensors.md).

ROS1 Noetic package for two independent L1 range sensors, ceiling attachment,
wall perching, owner arbitration and one MAVROS command outlet.

> Safety: flight output defaults to disabled. This
> package never arms PX4. The terminal flight entry can switch between ALTCTL
> and OFFBOARD when `flight_enabled:=true`. Validate frames, signs, limits and
> failsafes in SITL/HITL before powered use.

## Active runtime chain

```text
ceiling L1 -> /sensor/ceiling/raw --┐
                                    ├-> sensor_range_manager
front L1   -> /sensor/front/raw ----┘       ├-> ceiling_attachment_decision --┐
                                            └-> wall_perch_decision ---------┤
RC -> PX4 -> MAVROS -> terminal_operator ------------------------------------┤
PX4 state/odom ---------------------------------------------------------------┤
                                                                              v
                                                        attachment_output_mux
                                                              ├-> MAVROS/PX4
                                                              └-> output owner
```

Both decisions publish the same `AttachmentControlCandidate` contract to the
output mux. Their behavior-specific Status messages remain diagnostic outputs;
the mux does not depend on either state-machine enum.

The unified runtime has exactly one MAVROS setpoint publisher:
`attachment_output_mux_node`.

## Source layout

```text
px4_wall_ceiling_control/
├── config/                  shared and behavior-specific YAML
├── docs/
│   ├── README.md            documentation index
│   ├── ceiling.md           ceiling behavior
│   ├── wall.md              wall behavior
│   ├── behaviors.md         detach/recovery branch behaviors
│   ├── sensors.md           L1 drivers, health, automatic recording
│   ├── rc.md                RC channels, start gesture, takeover
│   ├── terminal.md          terminal entry and mode handover
│   ├── console.md           test console
│   └── records/             dated validation records
├── launch/
│   ├── system/              primary combined runtime
│   └── sensors/             sensor-only utilities
├── msg/                     ROS interface contracts
├── scripts/
│   ├── sensors/             hardware adapters and range validation
│   ├── operator/            RC/terminal command gate
│   ├── decisions/           ceiling and wall behavior decisions
│   ├── outputs/             owner mux and MAVROS output
│   └── test_support/        flight logging and test support
├── src/px4_wall_ceiling_control/
│   ├── adapters/            odometry and MAVROS message boundaries
│   ├── domain/              ROS-independent geometry, hold and owner logic
│   └── freshness.py         shared validation helpers
└── test/                    automated safety tests
```

Source files are grouped by responsibility. Installed ROS node names remain
unchanged, so existing `type="..._node.py"` launch entries still work.

## Build and tests

```bash
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make --pkg px4_wall_ceiling_control
source devel/setup.bash
catkin_make run_tests_px4_wall_ceiling_control
catkin_test_results
```

The three Python suites under `test/` cover ceiling attachment, wall perch and incline attachment. The wall suite also runs shared flight-safety tests once. Historical samples are stored in `test/replay_logs/`.

## Launch entry points

| Purpose | Launch file | Real MAVROS output |
|---|---|---|
| Unified ceiling + wall runtime | `launch/system/attachment_system_mavros.launch` | Disabled by default |
| Terminal triggered ALTCTL/OFFBOARD flight | `launch/system/attachment_terminal_flight.launch` | Enabled with `flight_enabled:=true` |
| Dual sensor input only | `launch/sensors/lidar_dual.launch` | None |

Typical sensor-only test:

```bash
roslaunch px4_wall_ceiling_control lidar_dual.launch \
  ceiling_serial_port:=/dev/serial/by-path/CEILING_DEVICE \
  front_serial_port:=/dev/serial/by-path/FRONT_DEVICE
```

Unified runtime with real inputs but inhibited outputs:

```bash
roslaunch px4_wall_ceiling_control attachment_system_mavros.launch \
  ceiling_serial_port:=/dev/serial/by-path/CEILING_DEVICE \
  front_serial_port:=/dev/serial/by-path/FRONT_DEVICE \
  ceiling_enabled:=true wall_enabled:=true \
  output_enabled:=false
```

## Configuration ownership

| File | Owns |
|---|---|
| `config/sensors.yaml` | Sensor drivers and two-channel range manager |
| `config/ceiling_attachment.yaml` | Ceiling decision and controller parameters |
| `config/wall_perch.yaml` | Wall decision and attitude planner parameters |
| `config/attachment_output.yaml` | Owner mux and MAVROS output |

Keep topic names in these YAML files and launch overrides. Algorithm code
should not acquire additional deployment-specific topic names.

## Documentation

- [文档索引](docs/README.md)
- [System architecture](docs/architecture.md)
- [Ceiling behavior](docs/ceiling.md)
- [Wall behavior](docs/wall.md)
- [Branch behaviors](docs/behaviors.md)
- [Sensors and recording](docs/sensors.md)
- [RC operation](docs/rc.md)
- [Terminal entry and handover](docs/terminal.md)
- [Test console](docs/console.md)

## 一键遥控器接管

支持 ABORT 中从实测姿态平滑跟随遥控器，再交回原 ALTCTL / POSCTL。
[rc_takeover.py](scripts/02operator/rc_takeover.py) 是可选的终端工具。运行以下命令会向 `/attachment/rc_takeover` 申请接管，实际交接由后台节点完成。

```bash
rosrun px4_wall_ceiling_control rc_takeover.py
```

当前测试台没有独立的“遥控器接管”按钮。吸顶页面的“确认交回 POSCTL”用于离顶并恢复稳定后确认交回定点模式，发送的是 `ceiling_handover` 请求。详见[测试台说明](docs/console.md)。
