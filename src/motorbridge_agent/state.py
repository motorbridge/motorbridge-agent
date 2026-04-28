"""Global state manager for controllers, motors, and arms.

Holds all live hardware references so that MCP tool functions can operate
on them across calls.  Uses a process-wide singleton pattern.
"""

from __future__ import annotations

import logging
import threading
from dataclasses import dataclass, field
from typing import Any, Optional

from motorbridge_agent.safety import SafetyManager

logger = logging.getLogger(__name__)

# Lazy imports for optional / heavy packages.
# motorbridge is required; motorbridge_arm is optional.
_CONTROLLER_CLS: Any = None
_MOTOR_CLS: Any = None
_MODE_CLS: Any = None
_MOTOR_STATE_CLS: Any = None
_DEMO_MODE = False


def enable_demo_mode() -> None:
    """Switch to simulated hardware (no CAN bus or motorbridge lib needed)."""
    global _DEMO_MODE, _CONTROLLER_CLS
    _DEMO_MODE = True
    from motorbridge_agent.demo import SimController

    _CONTROLLER_CLS = SimController


def _ensure_motorbridge() -> None:
    global _CONTROLLER_CLS, _MOTOR_CLS, _MODE_CLS, _MOTOR_STATE_CLS
    if _CONTROLLER_CLS is not None:
        return
    if _DEMO_MODE:
        from motorbridge_agent.demo import SimController

        _CONTROLLER_CLS = SimController
        return
    from motorbridge import Controller, Motor, Mode, MotorState  # type: ignore[attr-defined]

    _CONTROLLER_CLS = Controller
    _MOTOR_CLS = Motor
    _MODE_CLS = Mode
    _MOTOR_STATE_CLS = MotorState


# Optional arm support
_ARM_CLS: Any = None
_ARM_CONFIG_CLS: Any = None
_ARM_STATE_CLS: Any = None
_ARM_POSE_CLS: Any = None
HAS_ARM = False


def _ensure_arm() -> bool:
    global _ARM_CLS, _ARM_CONFIG_CLS, _ARM_STATE_CLS, _ARM_POSE_CLS, HAS_ARM
    if HAS_ARM:
        return True
    try:
        from motorbridge_arm import Arm, ArmConfig, ArmState, Pose6D  # type: ignore[import-untyped]

        _ARM_CLS = Arm
        _ARM_CONFIG_CLS = ArmConfig
        _ARM_STATE_CLS = ArmState
        _ARM_POSE_CLS = Pose6D
        HAS_ARM = True
        return True
    except ImportError:
        return False


# ---------------------------------------------------------------------------
# Metadata records
# ---------------------------------------------------------------------------

@dataclass
class MotorMeta:
    """Metadata tracked per registered motor."""

    vendor: str
    model: str
    motor_id: int
    feedback_id: int
    mode: Optional[int] = None  # last set Mode value


@dataclass
class ControllerRecord:
    """Wraps a live Controller with its ID and motors."""

    id: str
    transport: str
    channel: str
    controller: Any  # motorbridge.Controller
    motors: dict[int, Any] = field(default_factory=dict)  # motor_id -> Motor
    motor_meta: dict[int, MotorMeta] = field(default_factory=dict)


@dataclass
class ArmRecord:
    """Wraps a live Arm with its ID."""

    id: str
    config_path: str
    arm: Any  # motorbridge_arm.Arm


# ---------------------------------------------------------------------------
# StateManager singleton
# ---------------------------------------------------------------------------

class StateManager:
    """Process-wide singleton that owns all hardware sessions."""

    _instance: Optional[StateManager] = None
    _lock = threading.Lock()

    def __init__(self) -> None:
        self.controllers: dict[str, ControllerRecord] = {}
        self.arms: dict[str, ArmRecord] = {}
        self.safety = SafetyManager()
        self._ctrl_seq = 0
        self._arm_seq = 0

    @classmethod
    def get(cls) -> StateManager:
        if cls._instance is None:
            with cls._lock:
                if cls._instance is None:
                    cls._instance = cls()
        return cls._instance

    # ---- controller lifecycle --------------------------------------------

    def create_controller(self, transport: str, channel: str, baud: int = 921600) -> ControllerRecord:
        _ensure_motorbridge()
        Controller = _CONTROLLER_CLS

        if transport == "socketcan":
            ctrl = Controller(channel=channel)
        elif transport == "socketcanfd":
            ctrl = Controller.from_socketcanfd(channel=channel)
        elif transport == "dm_serial":
            ctrl = Controller.from_dm_serial(serial_port=channel, baud=baud)
        else:
            raise ValueError(f"Unknown transport: {transport}")

        self._ctrl_seq += 1
        cid = f"ctrl-{self._ctrl_seq}"
        rec = ControllerRecord(id=cid, transport=transport, channel=channel, controller=ctrl)
        self.controllers[cid] = rec
        logger.info("Controller connected: %s (%s @ %s)", cid, transport, channel)
        return rec

    def get_controller(self, controller_id: str) -> ControllerRecord:
        rec = self.controllers.get(controller_id)
        if rec is None:
            raise KeyError(f"Controller '{controller_id}' not found. Use controller_connect first.")
        return rec

    def remove_controller(self, controller_id: str) -> None:
        rec = self.controllers.pop(controller_id, None)
        if rec is None:
            raise KeyError(f"Controller '{controller_id}' not found.")
        # Clean up safety limits for all motors on this controller
        for mid in list(rec.motors.keys()):
            self.safety.remove_limits(controller_id, mid)
        try:
            rec.controller.shutdown()
        except Exception as exc:
            logger.warning("Error shutting down controller %s: %s", controller_id, exc)
        try:
            rec.controller.close()
        except Exception:
            pass
        logger.info("Controller disconnected: %s", controller_id)

    # ---- motor management ------------------------------------------------

    def add_motor(
        self, controller_id: str, vendor: str, motor_id: int, feedback_id: int, model: str
    ) -> ControllerRecord:
        rec = self.get_controller(controller_id)
        if motor_id in rec.motors:
            raise ValueError(
                f"Motor {motor_id} already registered on {controller_id}. Remove it first."
            )
        ctrl = rec.controller
        add_fn = {
            "damiao": ctrl.add_damiao_motor,
            "robstride": ctrl.add_robstride_motor,
            "myactuator": ctrl.add_myactuator_motor,
            "hexfellow": ctrl.add_hexfellow_motor,
            "hightorque": ctrl.add_hightorque_motor,
        }.get(vendor)
        if add_fn is None:
            raise ValueError(
                f"Unknown vendor '{vendor}'. Supported: damiao, robstride, myactuator, hexfellow, hightorque"
            )
        motor = add_fn(motor_id=motor_id, feedback_id=feedback_id, model=model)
        rec.motors[motor_id] = motor
        rec.motor_meta[motor_id] = MotorMeta(
            vendor=vendor, model=model, motor_id=motor_id, feedback_id=feedback_id
        )
        logger.info("Motor added: %s/%d (%s %s)", controller_id, motor_id, vendor, model)
        return rec

    def get_motor(self, controller_id: str, motor_id: int) -> tuple[Any, MotorMeta]:
        rec = self.get_controller(controller_id)
        motor = rec.motors.get(motor_id)
        if motor is None:
            raise KeyError(
                f"Motor {motor_id} not found on {controller_id}. Use motor_add first."
            )
        return motor, rec.motor_meta[motor_id]

    # ---- arm management (optional) ---------------------------------------

    def create_arm(self, config_path: str) -> ArmRecord:
        if not _ensure_arm():
            raise RuntimeError(
                "motorbridge-arm is not installed. Install with: pip install 'motorbridge-agent[arm]'"
            )
        import yaml

        with open(config_path) as f:
            cfg_dict = yaml.safe_load(f)
        config = _ARM_CONFIG_CLS.from_dict(cfg_dict)
        arm = _ARM_CLS(config)
        arm.connect()

        self._arm_seq += 1
        aid = f"arm-{self._arm_seq}"
        rec = ArmRecord(id=aid, config_path=config_path, arm=arm)
        self.arms[aid] = rec
        logger.info("Arm connected: %s (%s)", aid, config_path)
        return rec

    def get_arm(self, arm_id: str) -> ArmRecord:
        rec = self.arms.get(arm_id)
        if rec is None:
            raise KeyError(f"Arm '{arm_id}' not found. Use arm_connect first.")
        return rec

    def remove_arm(self, arm_id: str) -> None:
        rec = self.arms.pop(arm_id, None)
        if rec is None:
            raise KeyError(f"Arm '{arm_id}' not found.")
        try:
            rec.arm.disable()
        except Exception:
            pass
        try:
            rec.arm.close()
        except Exception:
            pass
        logger.info("Arm disconnected: %s", arm_id)

    # ---- emergency stop --------------------------------------------------

    def emergency_stop_all(self) -> list[str]:
        """Activate e-stop and disable all hardware. Returns list of actions taken."""
        self.safety.activate_estop()
        actions: list[str] = []
        for cid, rec in self.controllers.items():
            try:
                rec.controller.disable_all()
                actions.append(f"Disabled all motors on {cid}")
            except Exception as exc:
                actions.append(f"FAILED to disable motors on {cid}: {exc}")
        for aid, rec in self.arms.items():
            try:
                rec.arm.estop()
                actions.append(f"E-stopped arm {aid}")
            except Exception as exc:
                actions.append(f"FAILED to e-stop arm {aid}: {exc}")
        return actions
