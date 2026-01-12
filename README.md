# manymove_minimal_hmi

Minimal Qt5 HMI to control `manymove_execution_manager` start/stop/reset services.

## Run

```bash
ros2 run manymove_minimal_hmi manymove_minimal_hmi
```

## Parameters

- `execute_action_name` (default: `execution_manager`)
- `start_service` (default: `/execution_manager/start`)
- `stop_service` (default: `/execution_manager/stop`)
- `reset_service` (default: `/execution_manager/reset`)

The UI listens to `<execute_action_name>/_action/feedback` and
`<execute_action_name>/_action/status` to determine running vs paused state.
