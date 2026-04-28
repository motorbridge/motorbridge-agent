"""Simulated motor backend for testing and demonstration.

Provides a drop-in replacement for real motorbridge hardware that runs entirely
in software.  Used by ``motorbridge-agent --demo`` so users can explore the
tool interface without any CAN bus or physical motors.
"""

from __future__ import annotations

import math
import time
import threading
from dataclasses import dataclass, field
from typing import Optional


class SimMotor:
    """Simulated single motor with realistic physics."""

    def __init__(self, motor_id: int, model: str = "4340") -> None:
        self.motor_id = motor_id
        self.model = model
        self.enabled = False
        self.mode = 1  # MIT
        self.pos = 0.0  # rad
        self.vel = 0.0  # rad/s
        self.torq = 0.0  # Nm
        self.t_mos = 35.0  # °C
        self.t_rotor = 30.0  # °C
        self.status_code = 0  # DISABLED
        self.target_pos = 0.0
        self.target_vel = 0.0
        self.kp = 0.0
        self.kd = 0.0
        self.tau = 0.0
        self._registers: dict[int, float] = {
            7: float(motor_id + 0x10),  # MST_ID
            8: float(motor_id),  # ESC_ID
            9: 500.0,  # TIMEOUT
            10: 1.0,  # CTRL_MODE
            21: 12.5,  # PMAX
            22: 30.0,  # VMAX
            23: 10.0,  # TMAX
        }

    def enable(self) -> None:
        self.enabled = True
        self.status_code = 1  # ENABLED

    def disable(self) -> None:
        self.enabled = False
        self.status_code = 0

    def clear_error(self) -> None:
        self.status_code = 1 if self.enabled else 0

    def set_zero_position(self) -> None:
        self.pos = 0.0
        self.target_pos = 0.0

    def ensure_mode(self, mode: int, timeout_ms: int = 1000) -> None:
        self.mode = mode
        self._registers[10] = float(mode)

    def send_mit(self, pos: float, vel: float, kp: float, kd: float, tau: float) -> None:
        self.target_pos = pos
        self.target_vel = vel
        self.kp = kp
        self.kd = kd
        self.tau = tau
        self._step()

    def send_pos_vel(self, pos: float, vlim: float) -> None:
        self.target_pos = pos
        self.target_vel = vlim
        self.kp = 20.0
        self.kd = 1.0
        self.tau = 0.0
        self._step()

    def send_vel(self, vel: float) -> None:
        self.target_vel = vel
        self.vel = vel
        self.t_mos = max(35.0, 35.0 + abs(vel) * 0.5)
        self.t_rotor = max(30.0, 30.0 + abs(vel) * 0.3)

    def send_force_pos(self, pos: float, vlim: float, ratio: float) -> None:
        self.target_pos = pos
        self.target_vel = vlim
        self.kp = 20.0 * ratio
        self.kd = 1.0 * ratio
        self.tau = 0.0
        self._step()

    def store_parameters(self) -> None:
        pass

    def request_feedback(self) -> None:
        pass

    def get_state(self) -> "SimMotorState":
        return SimMotorState(
            can_id=self.motor_id,
            arbitration_id=self.motor_id,
            status_code=self.status_code,
            pos=self.pos,
            vel=self.vel,
            torq=self.torq,
            t_mos=self.t_mos,
            t_rotor=self.t_rotor,
        )

    def get_register_f32(self, rid: int, timeout_ms: int = 1000) -> float:
        if rid in self._registers:
            return self._registers[rid]
        raise RuntimeError(f"Register {rid} read timeout (sim)")

    def get_register_u32(self, rid: int, timeout_ms: int = 1000) -> int:
        if rid in self._registers:
            return int(self._registers[rid])
        raise RuntimeError(f"Register {rid} read timeout (sim)")

    def write_register_f32(self, rid: int, value: float) -> None:
        self._registers[rid] = value

    def write_register_u32(self, rid: int, value: int) -> None:
        self._registers[rid] = float(value)

    def damiao_get_param_f32(self, param_id: int, timeout_ms: int = 1000) -> float:
        return self.get_register_f32(param_id, timeout_ms)

    def damiao_get_param_u32(self, param_id: int, timeout_ms: int = 1000) -> int:
        return self.get_register_u32(param_id, timeout_ms)

    def damiao_write_param_f32(self, param_id: int, value: float) -> None:
        self.write_register_f32(param_id, value)

    def damiao_write_param_u32(self, param_id: int, value: int) -> None:
        self.write_register_u32(param_id, value)

    def set_can_timeout_ms(self, timeout_ms: int) -> None:
        self._registers[9] = float(timeout_ms)

    def _step(self) -> None:
        """Simulate one physics step: spring-damper towards target."""
        dt = 0.01
        error = self.target_pos - self.pos
        self.torq = self.kp * error + self.kd * (self.target_vel - self.vel) + self.tau
        self.vel += self.torq * dt
        self.pos += self.vel * dt
        self.t_mos = max(35.0, 35.0 + abs(self.torq) * 0.3)
        self.t_rotor = max(30.0, 30.0 + abs(self.vel) * 0.2 + abs(self.torq) * 0.1)


@dataclass(frozen=True)
class SimMotorState:
    can_id: int
    arbitration_id: int
    status_code: int
    pos: float
    vel: float
    torq: float
    t_mos: float
    t_rotor: float


class SimController:
    """Simulated CAN bus controller with multiple motors."""

    def __init__(self, transport: str = "socketcan", channel: str = "can0") -> None:
        self.transport = transport
        self.channel = channel
        self._motors: dict[int, SimMotor] = {}

    def add_damiao_motor(self, motor_id: int, feedback_id: int, model: str) -> SimMotor:
        m = SimMotor(motor_id, model)
        self._motors[motor_id] = m
        return m

    def add_robstride_motor(self, motor_id: int, feedback_id: int, model: str) -> SimMotor:
        return self.add_damiao_motor(motor_id, feedback_id, model)

    def add_myactuator_motor(self, motor_id: int, feedback_id: int, model: str) -> SimMotor:
        return self.add_damiao_motor(motor_id, feedback_id, model)

    def add_hexfellow_motor(self, motor_id: int, feedback_id: int, model: str) -> SimMotor:
        return self.add_damiao_motor(motor_id, feedback_id, model)

    def add_hightorque_motor(self, motor_id: int, feedback_id: int, model: str) -> SimMotor:
        return self.add_damiao_motor(motor_id, feedback_id, model)

    def enable_all(self) -> None:
        for m in self._motors.values():
            m.enable()

    def disable_all(self) -> None:
        for m in self._motors.values():
            m.disable()

    def poll_feedback_once(self) -> None:
        pass

    def shutdown(self) -> None:
        self.disable_all()

    def close(self) -> None:
        pass

    def close_bus(self) -> None:
        pass
