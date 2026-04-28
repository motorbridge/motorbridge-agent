"""High-level workflow tools – the tools an AI uses 90% of the time.

These composite tools collapse multi-step sequences into single calls:

  setup   → connect + add motors + enable + set mode   (was 4-5 calls)
  move    → send command + get state                    (was 2 calls)
  status  → poll + read all states                      (was 2 calls)
  shutdown → disable all + disconnect                    (was 2 calls)
"""

from __future__ import annotations

import json
import time

from motorbridge_agent.safety import SafetyError
from motorbridge_agent.state import StateManager
from motorbridge_agent.tools._helpers import (
    _S,
    ok,
    err,
    full_state,
    state_dict,
    decode_status,
    MODE_NAMES,
)


def register(mcp: object) -> None:
    """Register workflow tools on the FastMCP instance."""

    # ------------------------------------------------------------------ #
    # setup — one-shot motor initialisation                                #
    # ------------------------------------------------------------------ #

    @mcp.tool()
    def setup(
        transport: str = "socketcan",
        channel: str = "can0",
        baud: int = 921600,
        vendor: str = "damiao",
        model: str = "4340",
        motor_ids: str = "1",
        feedback_id: int = 0xFE,
        mode: int = 1,
    ) -> str:
        """One-shot motor setup: connect controller, add motors, enable, set mode.

        This is the **fastest way** to get motors running. Call this first.
        Replaces: controller_connect → motor_add × N → motor_enable × N → motor_set_mode × N

        Args:
            transport: "socketcan", "socketcanfd", or "dm_serial".
            channel: CAN interface (e.g. "can0") or serial port.
            baud: Baud rate (dm_serial only).
            vendor: Motor vendor – "damiao", "robstride", "myactuator", "hexfellow", "hightorque".
            model: Motor model (e.g. "4340", "rs-00").
            motor_ids: Comma-separated CAN IDs to register (e.g. "1,2,3").
            feedback_id: Feedback CAN ID for all motors (default 0xFE = 254).
            mode: Control mode: 1=MIT, 2=POS_VEL, 3=VEL, 4=FORCE_POS.

        Returns:
            JSON with controller_id, registered motors, and initial states.
        """
        try:
            mgr = _S()
            # 1. Connect controller
            rec = mgr.create_controller(transport, channel, baud)
            cid = rec.id

            # 2. Parse motor IDs and register each
            ids = [int(x.strip()) for x in motor_ids.split(",") if x.strip()]
            registered = []
            for mid in ids:
                mgr.add_motor(cid, vendor, mid, feedback_id, model)
                registered.append(mid)

            # 3. Enable all
            rec.controller.enable_all()

            # 4. Set mode on all
            if mode in MODE_NAMES:
                from motorbridge import Mode  # type: ignore[attr-defined]
                mode_map = {1: Mode.MIT, 2: Mode.POS_VEL, 3: Mode.VEL, 4: Mode.FORCE_POS}
                for mid in registered:
                    motor, meta = mgr.get_motor(cid, mid)
                    try:
                        motor.ensure_mode(mode_map[mode], timeout_ms=1000)
                        meta.mode = mode
                    except Exception:
                        pass

            return ok(
                controller_id=cid,
                transport=transport,
                channel=channel,
                motors=registered,
                mode=mode,
                mode_name=MODE_NAMES.get(mode, "?"),
                hint="Motors ready. Use 'move' to send commands, 'status' to read states.",
            )
        except Exception as exc:
            return err(str(exc))

    # ------------------------------------------------------------------ #
    # move — unified movement with auto-mode detection                     #
    # ------------------------------------------------------------------ #

    @mcp.tool()
    def move(
        controller_id: str,
        motor_id: int,
        pos: float = 0.0,
        vel: float = 0.0,
        vlim: float = 3.0,
        kp: float = 10.0,
        kd: float = 1.0,
        tau: float = 0.0,
        ratio: float = 1.0,
        mode: int = 0,
    ) -> str:
        """Move a motor. Returns updated state immediately (saves a round trip).

        Automatically uses the motor's current mode unless ``mode`` is specified.
        Replaces: motor_send_mit / motor_send_pos_vel / motor_send_vel / motor_send_force_pos
                  + motor_get_state.

        Args:
            controller_id: Target controller.
            motor_id: Motor to move.
            pos: Target position (rad).
            vel: Target velocity (rad/s).
            vlim: Velocity limit (rad/s, for POS_VEL / FORCE_POS).
            kp: Position stiffness (Nm/rad, MIT mode).
            kd: Velocity damping (Nm/(rad/s), MIT mode).
            tau: Feed-forward torque (Nm, MIT mode).
            ratio: Torque limit ratio 0-1 (FORCE_POS mode).
            mode: Override mode: 0=use current, 1=MIT, 2=POS_VEL, 3=VEL, 4=FORCE_POS.

        Returns:
            JSON with sent command and updated motor state.
        """
        mgr = _S()
        try:
            mgr.safety.require_not_estop()
            motor, meta = mgr.get_motor(controller_id, motor_id)
            use_mode = mode if mode != 0 else (meta.mode or 1)

            # Switch mode if needed
            if mode != 0 and meta.mode != mode:
                from motorbridge import Mode  # type: ignore[attr-defined]
                mode_map = {1: Mode.MIT, 2: Mode.POS_VEL, 3: Mode.VEL, 4: Mode.FORCE_POS}
                motor.ensure_mode(mode_map[mode], timeout_ms=500)
                meta.mode = mode
                use_mode = mode

            # Safety validation
            safe_pos = mgr.safety.clamp_position(controller_id, motor_id, pos) if use_mode != 3 else 0.0
            safe_vel = mgr.safety.clamp_velocity(controller_id, motor_id, vel if use_mode != 2 else vlim)
            if use_mode in (1,):
                safe_kp = mgr.safety.clamp_kp(controller_id, motor_id, kp)
                safe_kd = mgr.safety.clamp_kd(controller_id, motor_id, kd)
                safe_tau = mgr.safety.clamp_torque(controller_id, motor_id, tau)

            # Send command
            if use_mode == 1:
                motor.send_mit(safe_pos, safe_vel, safe_kp, safe_kd, safe_tau)
            elif use_mode == 2:
                motor.send_pos_vel(safe_pos, safe_vel)
            elif use_mode == 3:
                motor.send_vel(mgr.safety.clamp_velocity(controller_id, motor_id, vel))
            elif use_mode == 4:
                ratio = max(0.0, min(1.0, ratio))
                motor.send_force_pos(safe_pos, safe_vel, ratio)

            # Read state
            time.sleep(0.01)
            rec = mgr.get_controller(controller_id)
            rec.controller.poll_feedback_once()
            state = motor.get_state()

            result: dict = {
                "mode": use_mode,
                "mode_name": MODE_NAMES.get(use_mode, "?"),
                "command": {"pos": pos, "vel": vel},
            }
            if state is not None:
                result["state"] = full_state(controller_id, motor_id, state)
            return ok(
                action="moved",
                controller_id=controller_id,
                motor_id=motor_id,
                **result,
            )
        except SafetyError as exc:
            return err(f"SAFETY: {exc}")
        except Exception as exc:
            return err(str(exc))

    # ------------------------------------------------------------------ #
    # status — unified state query                                         #
    # ------------------------------------------------------------------ #

    @mcp.tool()
    def status(
        controller_id: str = "",
        motor_id: int = 0,
        poll: bool = False,
    ) -> str:
        """Get motor or system status.

        - No arguments → full system report (controllers, motors, e-stop state)
        - controller_id only → all motors on that controller
        - controller_id + motor_id → single motor detail

        Args:
            controller_id: Controller to query. Empty = system overview.
            motor_id: Specific motor. 0 = all motors on controller.
            poll: Request fresh feedback from motors before reading.
        """
        mgr = _S()

        # System overview
        if not controller_id:
            ctrls = []
            for cid, rec in mgr.controllers.items():
                motors_info = []
                for mid, meta in rec.motor_meta.items():
                    motors_info.append({
                        "motor_id": mid, "vendor": meta.vendor,
                        "model": meta.model, "mode": MODE_NAMES.get(meta.mode, "?"),
                    })
                ctrls.append({
                    "controller_id": cid, "transport": rec.transport,
                    "channel": rec.channel, "motors": motors_info,
                })
            return json.dumps({
                "estop_active": mgr.safety.estop_active,
                "controllers": ctrls,
                "arm_count": len(mgr.arms),
            })

        # All motors on a controller
        rec = mgr.controllers.get(controller_id)
        if rec is None:
            return err(f"Controller '{controller_id}' not found.")

        if poll:
            for mid, m in rec.motors.items():
                try:
                    m.request_feedback()
                except Exception:
                    pass
            time.sleep(0.01)
            rec.controller.poll_feedback_once()

        # Single motor
        if motor_id != 0:
            motor = rec.motors.get(motor_id)
            if motor is None:
                return err(f"Motor {motor_id} not found on {controller_id}.")
            state = motor.get_state()
            if state is None:
                return ok(controller_id=controller_id, motor_id=motor_id, state=None,
                          hint="No feedback yet. Set poll=True or send a command first.")
            meta = rec.motor_meta[motor_id]
            lim = mgr.safety.get_limits(controller_id, motor_id)
            return json.dumps({
                "controller_id": controller_id,
                "motor_id": motor_id,
                "vendor": meta.vendor,
                "model": meta.model,
                "mode": MODE_NAMES.get(meta.mode, "?"),
                "state": full_state(controller_id, motor_id, state),
                "limits": {
                    "pos_range": [lim.pos_min, lim.pos_max],
                    "vel_max": lim.vel_max,
                    "torq_max": lim.torq_max,
                },
            })

        # All motors
        states = {}
        for mid, m in rec.motors.items():
            s = m.get_state()
            states[str(mid)] = full_state(controller_id, mid, s) if s else None
        return json.dumps({"controller_id": controller_id, "states": states})

    # ------------------------------------------------------------------ #
    # shutdown — graceful teardown                                         #
    # ------------------------------------------------------------------ #

    @mcp.tool()
    def shutdown(controller_id: str = "") -> str:
        """Disable all motors and disconnect controller(s).

        Args:
            controller_id: Controller to shut down. Empty = shut down ALL controllers.
        """
        mgr = _S()
        actions: list[str] = []
        targets = [controller_id] if controller_id else list(mgr.controllers.keys())
        for cid in targets:
            if cid not in mgr.controllers:
                actions.append(f"SKIP {cid}: not found")
                continue
            try:
                mgr.controllers[cid].controller.disable_all()
                actions.append(f"Disabled motors on {cid}")
            except Exception as exc:
                actions.append(f"Failed to disable {cid}: {exc}")
            try:
                mgr.remove_controller(cid)
                actions.append(f"Disconnected {cid}")
            except Exception as exc:
                actions.append(f"Failed to disconnect {cid}: {exc}")
        return ok(action="shutdown", details=actions)
