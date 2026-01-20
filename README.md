# manymove_minimal_hmi

Minimal Qt5 HMI to control `manymove_execution_manager` services or
`joint_trajectory_controller` soft stop commands.

## Run

```bash
ros2 run manymove_minimal_hmi manymove_minimal_hmi
```

## Build (updated version)

```bash
colcon build --packages-select manymove_minimal_hmi
source install/setup.bash
ros2 pkg prefix manymove_minimal_hmi
```

## Soft stop mode example

```bash
ros2 run manymove_minimal_hmi manymove_minimal_hmi --ros-args \
  -p command_mode:=soft_stop \
  -p soft_stop_topic:=/panda_arm_controller/soft_stop \
  -p soft_stop_state_topic:=/panda_arm_controller/soft_stop_state \
  -p soft_stop_duration:=0.5
```

## Parameters

- `execute_action_name` (default: `execution_manager`)
- `command_mode` (default: `service`, options: `service`, `signal`, `soft_stop`)
- `start_service` (default: `/execution_manager/start`)
- `stop_service` (default: `/execution_manager/stop`)
- `reset_service` (default: `/execution_manager/reset`)
- `signal_topic` (default: `/execution_manager/signal`)
- `signal_ack_topic` (default: `/execution_manager/signal_ack`)
- `signal_ack_timeout_ms` (default: `1200`)
- `soft_stop_topic` (default: `/joint_trajectory_controller/soft_stop`)
- `soft_stop_state_topic` (default: `/joint_trajectory_controller/soft_stop_state`)
- `soft_stop_duration` (default: `0.5`)

The UI listens to `<execute_action_name>/_action/feedback` and
`<execute_action_name>/_action/status` to determine running vs paused state.
When `command_mode` is `signal`, it publishes to `signal_topic` and uses
`signal_ack_topic` as a fallback for button state if no action feedback/status
has been seen yet.
When `command_mode` is `soft_stop`, Start publishes a `control_msgs::msg::InterfaceValue`
with `target_factor` = `1.0` and `duration` = `soft_stop_duration`, Stop publishes
`target_factor` = `0.0` with the same duration, and Reset is disabled.
