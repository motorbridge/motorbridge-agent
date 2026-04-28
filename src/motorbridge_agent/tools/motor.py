"""Low-level motor lifecycle and control tools.

Use these when you need fine-grained control over individual steps.
For most tasks, the workflow tools (setup, move, status) are more efficient.
"""

from __future__ import annotations

from motorbridge_agent.state import StateManager
from motorbridge_agent.tools._helpers import _S, ok, err, MODE_NAMES


def register(mcp: object) -> None:

    @mcp.tool()
    def connect(
        transport: str = "socketcan",
        channel: str = "can0",
        baud: int = 921600,
    ) -> str:
        """Connect to a CAN bus controller (low-level).

        For quick setup, use ``setup`` instead – it connects + adds + enables in one call.

        Args:
            transport: "socketcan", "socketcanfd", or "dm_serial".
            channel: CAN interface or serial port.
            baud: Baud rate (dm_serial only, default 921600).
        """
        try:
            rec = _S().create_controller(transport, channel, baud)
            return ok(controller_id=rec.id, transport=transport, channel=channel)
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def disconnect(controller_id: str) -> str:
        """Disconnect and shut down a controller.

        Args:
            controller_id: Controller to disconnect.
        """
        try:
            _S().remove_controller(controller_id)
            return ok(action="disconnected", controller_id=controller_id)
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def add_motor(
        controller_id: str,
        vendor: str = "damiao",
        motor_id: int = 1,
        feedback_id: int = 0xFE,
        model: str = "4340",
    ) -> str:
        """Register a motor on a controller.

        Damiao models: 3507, 4310, 4310P, 4340, 4340P, 6006, 8006, 8009,
                       10010L, 10010, H3510, G6215, H6220, JH11, 6248P.
        RobStride: rs-00 through rs-06.  MyActuator: X8.

        Args:
            controller_id: Target controller.
            vendor: Motor vendor.
            motor_id: CAN ID the motor listens on.
            feedback_id: CAN ID for feedback (often 0xFE).
            model: Motor model string.
        """
        try:
            _S().add_motor(controller_id, vendor, motor_id, feedback_id, model)
            return ok(action="motor_added", controller_id=controller_id,
                      motor_id=motor_id, vendor=vendor, model=model)
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def set_power(
        controller_id: str,
        motor_id: int = 0,
        enabled: bool = True,
    ) -> str:
        """Enable or disable motors.

        Args:
            controller_id: Target controller.
            motor_id: Motor to enable/disable. 0 = all motors on controller.
            enabled: True = enable, False = disable.
        """
        try:
            mgr = _S()
            rec = mgr.get_controller(controller_id)
            if motor_id == 0:
                if enabled:
                    rec.controller.enable_all()
                else:
                    rec.controller.disable_all()
                return ok(action="all_enabled" if enabled else "all_disabled",
                          controller_id=controller_id)
            motor, _ = mgr.get_motor(controller_id, motor_id)
            if enabled:
                motor.enable()
            else:
                motor.disable()
            return ok(action="enabled" if enabled else "disabled",
                      controller_id=controller_id, motor_id=motor_id)
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def set_mode(
        controller_id: str,
        motor_id: int,
        mode: int,
        timeout_ms: int = 1000,
    ) -> str:
        """Set a motor's control mode.

        Modes: 1=MIT (impedance), 2=POS_VEL, 3=VEL, 4=FORCE_POS.

        Args:
            controller_id: Target controller.
            motor_id: Motor to configure.
            mode: Mode number 1-4.
            timeout_ms: Acknowledgement timeout.
        """
        try:
            motor, meta = _S().get_motor(controller_id, motor_id)
            from motorbridge import Mode  # type: ignore[attr-defined]
            mode_map = {1: Mode.MIT, 2: Mode.POS_VEL, 3: Mode.VEL, 4: Mode.FORCE_POS}
            if mode not in mode_map:
                return err(f"Invalid mode {mode}. Must be 1 (MIT), 2 (POS_VEL), 3 (VEL), or 4 (FORCE_POS).")
            motor.ensure_mode(mode_map[mode], timeout_ms=timeout_ms)
            meta.mode = mode
            return ok(controller_id=controller_id, motor_id=motor_id,
                      mode=mode, mode_name=mode_map[mode].name)
        except Exception as exc:
            return err(str(exc))
