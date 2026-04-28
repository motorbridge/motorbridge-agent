"""System tools — scanning, calibration, safety, emergency stop."""

from __future__ import annotations

import json
import time
from typing import Optional

from motorbridge_agent.safety import MotorLimits, SafetyError
from motorbridge_agent.state import StateManager
from motorbridge_agent.tools._helpers import _S, ok, err, decode_status


def register(mcp: object) -> None:

    @mcp.tool()
    def scan(
        controller_id: str = "",
        transport: str = "socketcan",
        channel: str = "can0",
        vendor: str = "damiao",
        model: str = "4340",
        start_id: int = 1,
        end_id: int = 10,
    ) -> str:
        """Scan CAN bus for motors.

        If controller_id is given, uses an existing controller.
        Otherwise auto-connects a temporary controller for scanning.

        For Damiao: reads registers 21/22/23 (PMAX/VMAX/TMAX) to identify models.

        Args:
            controller_id: Existing controller. Empty = auto-connect temporary.
            transport: Bus type for auto-connect.
            channel: CAN interface for auto-connect.
            vendor: Vendor to scan for.
            model: Model hint for probes.
            start_id: First CAN ID to probe.
            end_id: Last CAN ID to probe.
        """
        mgr = _S()
        auto = False
        if not controller_id:
            try:
                rec = mgr.create_controller(transport, channel)
                controller_id = rec.id
                auto = True
            except Exception as exc:
                return err(f"Failed to connect for scanning: {exc}")

        try:
            rec = mgr.get_controller(controller_id)
            ctrl = rec.controller
            add_fn = {
                "damiao": ctrl.add_damiao_motor,
                "robstride": ctrl.add_robstride_motor,
                "myactuator": ctrl.add_myactuator_motor,
                "hexfellow": ctrl.add_hexfellow_motor,
                "hightorque": ctrl.add_hightorque_motor,
            }.get(vendor)
            if add_fn is None:
                return err(f"Unknown vendor '{vendor}'")

            discovered: list[dict] = []
            for mid in range(start_id, end_id + 1):
                info: dict = {"motor_id": mid, "found": False}
                for fid in [0x00FE, mid + 0x10, 0x0011, 0x0017]:
                    if info["found"]:
                        break
                    try:
                        m = add_fn(motor_id=mid, feedback_id=fid, model=model)
                        if vendor == "damiao":
                            try:
                                pmax = m.get_register_f32(21, timeout_ms=120)
                                vmax = m.get_register_f32(22, timeout_ms=120)
                                tmax = m.get_register_f32(23, timeout_ms=120)
                                info.update(found=True, feedback_id=fid,
                                            pmax=round(pmax, 3), vmax=round(vmax, 3),
                                            tmax=round(tmax, 3))
                                break
                            except Exception:
                                pass
                        m.request_feedback()
                        time.sleep(0.02)
                        ctrl.poll_feedback_once()
                        state = m.get_state()
                        if state is not None and state.status_code != 0:
                            info.update(found=True, feedback_id=fid,
                                        status=decode_status(state.status_code))
                            break
                    except Exception:
                        continue
                if info["found"]:
                    discovered.append(info)
                time.sleep(0.002)

            result = {"vendor": vendor, "scanned": [start_id, end_id],
                      "discovered": discovered}
            if auto:
                mgr.remove_controller(controller_id)
                result["auto_connect"] = True
            return json.dumps(result)
        except Exception as exc:
            if auto:
                mgr.remove_controller(controller_id)
            return err(str(exc))

    @mcp.tool()
    def calibrate(
        controller_id: str,
        motor_id: int,
        store: bool = True,
    ) -> str:
        """Set current position as zero and optionally persist to flash.

        Motor should be DISABLED before calling this.

        Args:
            controller_id: Target controller.
            motor_id: Motor to calibrate.
            store: Persist zero offset to flash (default true).
        """
        try:
            motor, _ = _S().get_motor(controller_id, motor_id)
            motor.set_zero_position()
            if store:
                time.sleep(0.02)
                motor.store_parameters()
            return ok(action="zero_set" + ("_and_stored" if store else ""),
                      controller_id=controller_id, motor_id=motor_id)
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def register(
        controller_id: str,
        motor_id: int,
        register_id: int,
        value: float = 0.0,
        data_type: str = "f32",
        read: bool = True,
        timeout_ms: int = 1000,
    ) -> str:
        """Read or write a generic motor register (8-bit rid).

        For Damiao motors, prefer ``damiao_param`` which uses the vendor-specific
        16-bit protocol path.

        Args:
            controller_id: Target controller.
            motor_id: Motor to access.
            register_id: Register address (8-bit).
            value: Value to write (ignored when read=True).
            data_type: "f32" or "u32".
            read: True = read, False = write.
            timeout_ms: Read timeout.
        """
        try:
            motor, _ = _S().get_motor(controller_id, motor_id)
            if read:
                val = (motor.get_register_f32 if data_type == "f32"
                       else motor.get_register_u32)(register_id, timeout_ms)
                return ok(controller_id=controller_id, motor_id=motor_id,
                          register_id=register_id, value=val)
            else:
                if data_type == "f32":
                    motor.write_register_f32(register_id, float(value))
                else:
                    motor.write_register_u32(register_id, int(value))
                return ok(action="written", controller_id=controller_id,
                          motor_id=motor_id, register_id=register_id, value=value)
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def safety_limits(
        controller_id: str,
        motor_id: int,
        pos_min: Optional[float] = None,
        pos_max: Optional[float] = None,
        vel_max: Optional[float] = None,
        torq_max: Optional[float] = None,
    ) -> str:
        """Get or set safety limits for a motor.

        All movement commands are validated against these limits.
        Pass no limit values to read current limits only.

        Args:
            controller_id: Target controller.
            motor_id: Motor to configure.
            pos_min: Minimum position (rad).
            pos_max: Maximum position (rad).
            vel_max: Maximum velocity (rad/s).
            torq_max: Maximum torque (Nm).
        """
        try:
            _S().get_motor(controller_id, motor_id)
            lim = _S().safety.get_limits(controller_id, motor_id)
            changed = False
            if pos_min is not None:
                lim.pos_min = pos_min
                changed = True
            if pos_max is not None:
                lim.pos_max = pos_max
                changed = True
            if vel_max is not None:
                lim.vel_max = vel_max
                changed = True
            if torq_max is not None:
                lim.torq_max = torq_max
                changed = True
            if changed:
                _S().safety.set_limits(controller_id, motor_id, lim)
            return ok(
                controller_id=controller_id, motor_id=motor_id,
                limits={"pos_min": lim.pos_min, "pos_max": lim.pos_max,
                        "vel_max": lim.vel_max, "torq_max": lim.torq_max},
            )
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def emergency_stop() -> str:
        """GLOBAL EMERGENCY STOP. Disables ALL motors on ALL controllers immediately.

        All movement commands are blocked until ``release_estop`` is called.
        Use this whenever anything looks wrong.
        """
        actions = _S().emergency_stop_all()
        return json.dumps({"ok": True, "action": "emergency_stop", "details": actions})

    @mcp.tool()
    def release_estop() -> str:
        """Release the global emergency stop.

        Make sure the situation is safe before releasing.
        """
        _S().safety.release_estop()
        return ok(action="estop_released")
