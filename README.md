# manymove_minimal_hmi

Minimal Qt5 HMI to control `manymove_execution_manager` start/stop/reset services.

## Run

```bash
ros2 run manymove_minimal_hmi manymove_minimal_hmi
```

## Parameters

- `execute_action_name` (default: `execution_manager`)
- `command_mode` (default: `service`, options: `service`, `signal`)
- `start_service` (default: `/execution_manager/start`)
- `stop_service` (default: `/execution_manager/stop`)
- `reset_service` (default: `/execution_manager/reset`)
- `signal_topic` (default: `/execution_manager/signal`)
- `signal_ack_topic` (default: `/execution_manager/signal_ack`)
- `signal_ack_timeout_ms` (default: `1200`)

The UI listens to `<execute_action_name>/_action/feedback` and
`<execute_action_name>/_action/status` to determine running vs paused state.
When `command_mode` is `signal`, it publishes to `signal_topic` and uses
`signal_ack_topic` as a fallback for button state if no action feedback/status
has been seen yet.
