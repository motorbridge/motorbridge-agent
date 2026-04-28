"""Safety validation layer for motor control commands."""

from __future__ import annotations

from dataclasses import dataclass, field


class SafetyError(Exception):
    """Raised when a command violates safety constraints."""


@dataclass
class MotorLimits:
    """Configurable safety limits for a single motor."""

    pos_min: float = -12.56  # rad (~2 full turns)
    pos_max: float = 12.56
    vel_max: float = 30.0  # rad/s
    torq_max: float = 30.0  # Nm
    kp_max: float = 500.0
    kd_max: float = 50.0
    t_mos_warn: float = 70.0  # °C warning threshold
    t_mos_max: float = 85.0  # °C critical threshold
    t_rotor_warn: float = 70.0
    t_rotor_max: float = 85.0


@dataclass
class TempWarning:
    """Temperature warning detail."""

    sensor: str
    value: float
    limit: float


class SafetyManager:
    """Validates motor commands against safety limits.

    Every movement command must pass through this manager before reaching
    hardware.  It enforces position / velocity / torque bounds, tracks the
    emergency-stop flag, and flags temperature exceedances.
    """

    _DEFAULT = MotorLimits()

    def __init__(self) -> None:
        self._limits: dict[str, MotorLimits] = {}  # key = "ctrl_id:motor_id"
        self._estop = False

    # ---- emergency stop --------------------------------------------------

    @property
    def estop_active(self) -> bool:
        return self._estop

    def activate_estop(self) -> None:
        self._estop = True

    def release_estop(self) -> None:
        self._estop = False

    def require_not_estop(self) -> None:
        if self._estop:
            raise SafetyError(
                "Emergency stop is ACTIVE. Send 'release_estop' before issuing movement commands."
            )

    # ---- limits management -----------------------------------------------

    @staticmethod
    def _key(controller_id: str, motor_id: int) -> str:
        return f"{controller_id}:{motor_id}"

    def set_limits(self, controller_id: str, motor_id: int, limits: MotorLimits) -> None:
        self._limits[self._key(controller_id, motor_id)] = limits

    def get_limits(self, controller_id: str, motor_id: int) -> MotorLimits:
        return self._limits.get(self._key(controller_id, motor_id), self._DEFAULT)

    def remove_limits(self, controller_id: str, motor_id: int) -> None:
        self._limits.pop(self._key(controller_id, motor_id), None)

    # ---- parameter validation (clamping + warning) -----------------------

    def clamp_position(self, ctrl_id: str, motor_id: int, pos: float) -> float:
        lim = self.get_limits(ctrl_id, motor_id)
        if pos < lim.pos_min:
            raise SafetyError(
                f"Position {pos:.4f} rad is below minimum {lim.pos_min:.4f} rad"
            )
        if pos > lim.pos_max:
            raise SafetyError(
                f"Position {pos:.4f} rad exceeds maximum {lim.pos_max:.4f} rad"
            )
        return pos

    def clamp_velocity(self, ctrl_id: str, motor_id: int, vel: float) -> float:
        lim = self.get_limits(ctrl_id, motor_id)
        if abs(vel) > lim.vel_max:
            raise SafetyError(
                f"Velocity {vel:.4f} rad/s exceeds limit ±{lim.vel_max:.4f} rad/s"
            )
        return vel

    def clamp_torque(self, ctrl_id: str, motor_id: int, torque: float) -> float:
        lim = self.get_limits(ctrl_id, motor_id)
        if abs(torque) > lim.torq_max:
            raise SafetyError(
                f"Torque {torque:.4f} Nm exceeds limit ±{lim.torq_max:.4f} Nm"
            )
        return torque

    def clamp_kp(self, ctrl_id: str, motor_id: int, kp: float) -> float:
        lim = self.get_limits(ctrl_id, motor_id)
        if kp < 0 or kp > lim.kp_max:
            raise SafetyError(f"Kp {kp:.4f} is outside allowed range [0, {lim.kp_max:.4f}]")
        return kp

    def clamp_kd(self, ctrl_id: str, motor_id: int, kd: float) -> float:
        lim = self.get_limits(ctrl_id, motor_id)
        if kd < 0 or kd > lim.kd_max:
            raise SafetyError(f"Kd {kd:.4f} is outside allowed range [0, {lim.kd_max:.4f}]")
        return kd

    def check_temperatures(
        self, ctrl_id: str, motor_id: int, t_mos: float, t_rotor: float
    ) -> list[TempWarning]:
        lim = self.get_limits(ctrl_id, motor_id)
        warnings: list[TempWarning] = []
        if t_mos > lim.t_mos_warn:
            warnings.append(TempWarning("mosfet", t_mos, lim.t_mos_warn))
        if t_rotor > lim.t_rotor_warn:
            warnings.append(TempWarning("rotor", t_rotor, lim.t_rotor_warn))
        return warnings

    def is_temperature_critical(
        self, ctrl_id: str, motor_id: int, t_mos: float, t_rotor: float
    ) -> bool:
        lim = self.get_limits(ctrl_id, motor_id)
        return t_mos > lim.t_mos_max or t_rotor > lim.t_rotor_max
