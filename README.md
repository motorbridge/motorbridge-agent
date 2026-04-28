# motorbridge-agent

MCP server that turns any MCP-compatible AI (Claude Desktop, Cursor, etc.) into a motor control agent. Users speak natural language; the AI calls motorbridge hardware through this tool layer.

```
pip install motorbridge-agent
motorbridge-agent          # starts MCP stdio server
motorbridge-agent --demo   # simulated hardware, no CAN bus needed
```

## Quick Start

### 1. Install

```bash
pip install motorbridge-agent

# Optional: arm support
pip install "motorbridge-agent[arm]"
```

### 2. Configure your AI client

**Claude Desktop** — edit `~/Library/Application Support/Claude/claude_desktop_config.json`:

```json
{
  "mcpServers": {
    "motorbridge": {
      "command": "motorbridge-agent"
    }
  }
}
```

**Cursor / VS Code** — MCP settings:

```json
{
  "mcp": {
    "servers": {
      "motorbridge": {
        "command": "motorbridge-agent"
      }
    }
  }
}
```

**Demo mode** (no hardware):

```json
{
  "mcpServers": {
    "motorbridge": {
      "command": "motorbridge-agent",
      "args": ["--demo"]
    }
  }
}
```

### 3. Talk to your AI

> "Connect to CAN bus can0, add a Damiao 4340 motor at ID 1, enable it in MIT mode, and move it to 1.5 radians"

The AI will call:

```
setup(transport="socketcan", channel="can0", vendor="damiao", model="4340", motor_ids="1", mode=1)
move(controller_id="ctrl-1", motor_id=1, pos=1.5, kp=10.0, kd=1.0)
```

Done in **2 calls** instead of the traditional 6.

---

## Architecture

```
┌──────────────────────────────────────────────────────┐
│                  AI (Claude / Cursor)                 │
│          natural language → MCP tool calls           │
└────────────────────┬─────────────────────────────────┘
                     │ stdio
┌────────────────────▼─────────────────────────────────┐
│              motorbridge-agent (MCP)                  │
│                                                      │
│  ┌─────────┐ ┌───────┐ ┌────────┐ ┌──────┐ ┌─────┐ │
│  │workflow │ │ motor │ │ damiao │ │system│ │ arm │ │
│  │(4 tools)│ │(5)    │ │(3)     │ │(6)   │ │(4)  │ │
│  └────┬────┘ └───┬───┘ └───┬────┘ └──┬───┘ └──┬──┘ │
│       └──────────┴────────┴─────────┴────────┘    │
│                     │                               │
│              ┌──────▼──────┐                        │
│              │   state.py  │ session manager         │
│              │  safety.py  │ validation / e-stop    │
│              └──────┬──────┘                        │
└─────────────────────┼───────────────────────────────┘
                      │
        ┌─────────────┼─────────────────┐
        ▼             ▼                 ▼
  motorbridge    motorbridge-arm    demo.py
  (Python SDK)   (optional)        (simulated)
```

### Tool inventory (22 tools)

| Category | Tools | Purpose |
|----------|-------|---------|
| **Workflow** | `setup`, `move`, `status`, `shutdown` | One-shot composites — cover 90% of use cases |
| **Motor** | `connect`, `disconnect`, `add_motor`, `set_power`, `set_mode` | Fine-grained lifecycle control |
| **Damiao** | `damiao_param`, `damiao_dump`, `damiao_set_id` | Vendor-specific register access |
| **System** | `scan`, `calibrate`, `register`, `safety_limits`, `emergency_stop`, `release_estop` | Discovery, config, safety |
| **Arm** | `arm_setup`, `arm_move`, `arm_status`, `arm_control` | Robotic arm (optional, requires `motorbridge-arm`) |

### Workflow tools save tokens

| Before (49 tools, separate calls) | After (22 tools, composites) |
|---|---|
| `controller_connect` → `motor_add` → `motor_enable` → `motor_set_mode` → `motor_send_pos_vel` → `motor_get_state` (6 calls) | `setup` → `move` (**2 calls**) |
| `motor_request_feedback` → `motors_poll_feedback` → `motor_get_state` (3 calls) | `status(poll=True)` (**1 call**) |
| `motor_disable` → `controller_disconnect` (2 calls) | `shutdown` (**1 call**) |

---

## Supported Hardware

### Motors

| Vendor | Models | Modes | Transport |
|--------|--------|-------|-----------|
| **Damiao** | 3507, 4310, 4310P, 4340, 4340P, 6006, 8006, 8009, 10010L, 10010, H3510, G6215, H6220, JH11, 6248P | MIT, POS_VEL, VEL, FORCE_POS | SocketCAN, dm_serial, SocketCAN-FD |
| **RobStride** | rs-00 ~ rs-06 | MIT, POS_VEL, VEL | SocketCAN |
| **MyActuator** | X8 | MIT, POS_VEL, VEL | SocketCAN |
| **HighTorque** | ht_can v1.5.5 | MIT, POS_VEL, VEL | SocketCAN |
| **Hexfellow** | CANopen | MIT, POS_VEL | SocketCAN-FD |

### Arms (optional)

Any arm configured through `motorbridge-arm` YAML configs.

---

## Project Structure

```
motorbridge-agent/
├── pyproject.toml
└── src/motorbridge_agent/
    ├── __init__.py          # version
    ├── __main__.py          # CLI: motorbridge-agent [--demo]
    ├── server.py            # FastMCP setup + tool registration
    ├── state.py             # singleton session manager
    ├── safety.py            # parameter validation + e-stop
    ├── demo.py              # simulated hardware for testing
    └── tools/
        ├── __init__.py
        ├── _helpers.py      # shared: ok(), err(), state_dict(), constants
        ├── workflow.py      # setup, move, status, shutdown
        ├── motor.py         # connect, disconnect, add_motor, set_power, set_mode
        ├── damiao.py        # damiao_param, damiao_dump, damiao_set_id
        ├── system.py        # scan, calibrate, register, safety_limits, e-stop
        └── arm.py           # arm_setup, arm_move, arm_status, arm_control
```

---

## When motorbridge Python API Changes

The agent wraps `motorbridge` Python SDK (`>=0.2.4`). When the SDK adds or changes APIs, update the agent as follows:

### A. New motor vendor added (e.g. "vendor_x")

**Files to touch: 3**

1. **`state.py`** — add to the `add_fn` dispatch dict in `StateManager.add_motor`:

```python
"vendor_x": ctrl.add_vendor_x_motor,
```

2. **`tools/system.py`** — add to the `add_fn` dispatch in `scan()`:

```python
"vendor_x": ctrl.add_vendor_x_motor,
```

3. **`tools/_helpers.py`** — add model list to `VENDOR_MODELS`:

```python
"vendor_x": ["model_a", "model_b"],
```

No new tool needed — the generic `add_motor`, `move`, `register` tools already handle any vendor through the `motorbridge.Controller` / `motorbridge.Motor` classes.

### B. New method on Motor class (e.g. `motor.send_damping(damping)`)

**File to touch: 1**

1. **`tools/workflow.py`** — extend `move()` with a new mode branch:

```python
elif use_mode == 5:  # DAMPING
    motor.send_damping(damping)
```

Or add a dedicated tool in the appropriate `tools/*.py` module.

### C. New Motor field (e.g. `MotorState.current`)

**File to touch: 1**

1. **`tools/_helpers.py`** — add the field to `state_dict()`:

```python
"current_a": round(state.current, 6),
```

### D. New vendor-specific methods (like `damiao_*`)

**Create a new tools module.**

1. **`tools/vendor_x.py`** — follow `damiao.py` as a template:

```python
"""Vendor X specific tools."""

from __future__ import annotations
from motorbridge_agent.tools._helpers import _S, ok, err


def register(mcp: object) -> None:

    @mcp.tool()
    def vendor_x_configure(...) -> str:
        ...

    @mcp.tool()
    def vendor_x_calibrate(...) -> str:
        ...
```

2. **`server.py`** — import and register:

```python
from motorbridge_agent.tools import ..., vendor_x

vendor_x.register(mcp)
```

### E. Breaking API change in motorbridge

Update `pyproject.toml` dependency floor:

```toml
dependencies = [
    "motorbridge>=0.3.0",  # was >=0.2.4
]
```

Then fix any call sites in `tools/*.py` that used the old API.

---

## Adding motorbridge-arm or Other Integrations

### Adding motorbridge-arm support

Arm tools are already implemented in `tools/arm.py`. They auto-register when `motorbridge-arm` is installed:

```python
# state.py already handles this:
def _ensure_arm() -> bool:
    try:
        from motorbridge_arm import Arm, ArmConfig, ...
        HAS_ARM = True
        return True
    except ImportError:
        return False
```

To add new arm capabilities:

1. **`tools/arm.py`** — add new tool functions inside `register()`.
2. **`state.py`** — if the arm API adds new classes, update `_ensure_arm()`.

### Adding a new integration (e.g. ROS2, simulation)

1. Create `tools/ros2.py` (or `tools/sim.py`) following the same pattern:

```python
"""ROS2 bridge tools."""

def register(mcp: object) -> None:
    @mcp.tool()
    def ros2_publish(...) -> str:
        ...
```

2. Add optional dependency in `pyproject.toml`:

```toml
[project.optional-dependencies]
ros2 = ["rclpy>=3.0"]
```

3. Gate registration with an availability check:

```python
# server.py
try:
    import rclpy
    from motorbridge_agent.tools import ros2
    ros2.register(mcp)
except ImportError:
    pass
```

---

## Safety

Every movement command passes through `SafetyManager`:

- **Position / velocity / torque / kp / kd limits** — configurable per motor via `safety_limits`
- **Emergency stop** — global flag blocks all movement, disables all hardware
- **Temperature monitoring** — MOSFET and rotor temperature warnings in `status`
- **E-stop release** — requires explicit `release_estop` call before movement resumes

Default limits per motor:

| Parameter | Default |
|-----------|---------|
| Position range | ±12.56 rad (~2 turns) |
| Max velocity | 30.0 rad/s |
| Max torque | 30.0 Nm |
| Max kp | 500.0 Nm/rad |
| Max kd | 50.0 Nm/(rad/s) |
| MOSFET temp warning | 70 °C |
| MOSFET temp critical | 85 °C |

---

## Dependency Chain

```
motorbridge 0.2.4  (Rust core → C ABI → Python ctypes)
  │
  ├── motorbridge-agent 0.1.0  (mcp>=1.0.0, motorbridge>=0.2.4)
  │     └── optional: motorbridge-arm>=0.1.0
  │
  └── motorbridge-arm 0.1.0    (motorbridge>=0.2.4, pyyaml>=6.0)
        └── optional: pin>=3.3.1, numpy>=1.24, scipy>=1.10
```

---

## License

MIT
