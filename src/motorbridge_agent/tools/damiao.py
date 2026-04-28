"""Damiao motor specific tools — parameter access, ID config, diagnostics."""

from __future__ import annotations

import json
import time

from motorbridge_agent.tools._helpers import _S, ok, err, MODE_NAMES


def register(mcp: object) -> None:

    @mcp.tool()
    def damiao_param(
        controller_id: str,
        motor_id: int,
        param_id: int,
        value: float = 0.0,
        data_type: str = "f32",
        read: bool = True,
        timeout_ms: int = 1000,
    ) -> str:
        """Read or write a Damiao motor parameter (vendor-specific 16-bit param_id).

        Prefer this over the generic ``register`` tool for Damiao motors — it uses
        the dedicated vendor protocol path with wider parameter addressing.

        Key param_id values:
          7=MST_ID(feedback ID), 8=ESC_ID(command ID), 9=TIMEOUT,
          10=CTRL_MODE, 21=PMAX, 22=VMAX, 23=TMAX,
          25=KP_ASR(speed Kp), 26=KI_ASR(speed Ki),
          27=KP_APR(position Kp), 28=KI_APR(position Ki)

        Args:
            controller_id: Target controller.
            motor_id: Damiao motor.
            param_id: 16-bit parameter ID.
            value: Value to write (ignored when read=True).
            data_type: "f32" or "u32".
            read: True = read parameter, False = write parameter.
            timeout_ms: Read timeout.
        """
        try:
            motor, meta = _S().get_motor(controller_id, motor_id)
            if meta.vendor != "damiao":
                return err(f"Damiao-only tool. Motor vendor is '{meta.vendor}'.")
            if read:
                if data_type == "f32":
                    val = motor.damiao_get_param_f32(param_id, timeout_ms)
                else:
                    val = motor.damiao_get_param_u32(param_id, timeout_ms)
                return ok(controller_id=controller_id, motor_id=motor_id,
                          param_id=param_id, value=val)
            else:
                if data_type == "f32":
                    motor.damiao_write_param_f32(param_id, float(value))
                else:
                    motor.damiao_write_param_u32(param_id, int(value))
                return ok(action="written", controller_id=controller_id,
                          motor_id=motor_id, param_id=param_id, value=value)
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def damiao_dump(controller_id: str, motor_id: int) -> str:
        """Read all key Damiao identity and configuration registers at once.

        Returns: MST_ID, ESC_ID, TIMEOUT, CTRL_MODE, PMAX, VMAX, TMAX.

        Args:
            controller_id: Target controller.
            motor_id: Damiao motor to dump.
        """
        try:
            motor, meta = _S().get_motor(controller_id, motor_id)
            if meta.vendor != "damiao":
                return err(f"Damiao-only tool. Motor vendor is '{meta.vendor}'.")
            regs: dict[str, object] = {}
            spec = {
                7: ("MST_ID", "u32"), 8: ("ESC_ID", "u32"),
                9: ("TIMEOUT", "u32"), 10: ("CTRL_MODE", "u32"),
                21: ("PMAX", "f32"), 22: ("VMAX", "f32"), 23: ("TMAX", "f32"),
            }
            for rid, (name, dtype) in spec.items():
                try:
                    val = (motor.get_register_u32 if dtype == "u32"
                           else motor.get_register_f32)(rid, timeout_ms=200)
                    regs[name] = val
                    if rid == 10:
                        regs["CTRL_MODE_name"] = MODE_NAMES.get(val, "UNKNOWN")
                except Exception as exc:
                    regs[name] = f"error: {exc}"
            return json.dumps({"controller_id": controller_id, "motor_id": motor_id, "registers": regs})
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def damiao_set_id(
        controller_id: str,
        motor_id: int,
        new_motor_id: int = 0,
        new_feedback_id: int = 0,
        store: bool = True,
    ) -> str:
        """Change a Damiao motor's CAN IDs and optionally persist to flash.

        After changing IDs the motor only responds on the new addresses.
        You must re-register it with ``add_motor`` using the new IDs.

        IMPORTANT: Motor must be DISABLED before changing IDs.

        Args:
            controller_id: Target controller.
            motor_id: Current motor CAN ID.
            new_motor_id: New command CAN ID (ESC_ID). 0 = don't change.
            new_feedback_id: New feedback CAN ID (MST_ID). 0 = don't change.
            store: Persist to flash (default true).
        """
        try:
            motor, meta = _S().get_motor(controller_id, motor_id)
            if meta.vendor != "damiao":
                return err(f"Damiao-only tool. Motor vendor is '{meta.vendor}'.")
            changes: dict[str, object] = {}
            if new_motor_id:
                motor.write_register_u32(8, new_motor_id)
                changes["ESC_ID"] = new_motor_id
            if new_feedback_id:
                motor.write_register_u32(7, new_feedback_id)
                changes["MST_ID"] = new_feedback_id
            if store and changes:
                time.sleep(0.02)
                motor.store_parameters()
                changes["stored"] = True
            return ok(action="id_set", controller_id=controller_id,
                      motor_id=motor_id, changes=changes)
        except Exception as exc:
            return err(str(exc))
