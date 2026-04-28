"""Shared utilities for MCP tool implementations."""

from __future__ import annotations

import json

from motorbridge_agent.state import StateManager

_S = StateManager.get


def ok(**kw: object) -> str:
    return json.dumps({"ok": True, **kw})


def err(msg: str, **kw: object) -> str:
    return json.dumps({"ok": False, "error": msg, **kw})


# ---- status code decoding ------------------------------------------------

_STATUS_MAP = {
    0x0: "DISABLED",
    0x1: "ENABLED",
    0x2: "STARTING",
    0x8: "OVER_VOLTAGE",
    0x9: "UNDER_VOLTAGE",
    0xA: "OVER_CURRENT",
    0xB: "MOSFET_OVER_TEMP",
    0xC: "ROTOR_OVER_TEMP",
    0xD: "LOST_COMMUNICATION",
    0xE: "OVERLOAD",
}

MODE_NAMES = {1: "MIT", 2: "POS_VEL", 3: "VEL", 4: "FORCE_POS"}

DAMIAO_MODELS = [
    "3507", "4310", "4310P", "4340", "4340P",
    "6006", "8006", "8009", "10010L", "10010",
    "H3510", "G6215", "H6220", "JH11", "6248P",
]

VENDOR_MODELS = {
    "damiao": DAMIAO_MODELS,
    "robstride": ["rs-00", "rs-01", "rs-02", "rs-03", "rs-04", "rs-05", "rs-06"],
    "myactuator": ["X8"],
    "hexfellow": ["hexfellow"],
    "hightorque": ["hightorque"],
}


def decode_status(code: int) -> str:
    return _STATUS_MAP.get(code, f"UNKNOWN(0x{code:X})")


def state_dict(state: object) -> dict:
    return {
        "status": decode_status(state.status_code),
        "position_rad": round(state.pos, 6),
        "velocity_rad_s": round(state.vel, 6),
        "torque_nm": round(state.torq, 6),
        "mosfet_temp_c": round(state.t_mos, 2),
        "rotor_temp_c": round(state.t_rotor, 2),
    }


def full_state(ctrl_id: str, motor_id: int, state: object) -> dict:
    """State dict enriched with temperature warnings."""
    d = state_dict(state)
    mgr = _S()
    warnings = mgr.safety.check_temperatures(ctrl_id, motor_id, state.t_mos, state.t_rotor)
    if warnings:
        d["temperature_warnings"] = [
            f"{w.sensor}: {w.value:.1f}°C > {w.limit:.1f}°C" for w in warnings
        ]
    if mgr.safety.is_temperature_critical(ctrl_id, motor_id, state.t_mos, state.t_rotor):
        d["temperature_critical"] = True
    return d
