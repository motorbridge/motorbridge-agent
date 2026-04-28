"""MCP server entry point – creates the FastMCP instance and registers all tools.

The actual tool implementations live in ``motorbridge_agent.tools`` submodules.
Each module exports a ``register(mcp)`` function that wires its tools onto the
server instance.  This file just orchestrates the wiring and provides ``main()``.
"""

from __future__ import annotations

import logging

from mcp.server.fastmcp import FastMCP

from motorbridge_agent.tools import workflow, motor, damiao, system, arm

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# MCP server instance
# ---------------------------------------------------------------------------

mcp = FastMCP(
    "motorbridge-agent",
    instructions=(
        "Motor control agent powered by motorbridge. Controls real motors over CAN bus.\n\n"
        "Quick start:\n"
        "  1. setup  – connect bus + register + enable motors (one call)\n"
        "  2. move   – send movement command (returns state, saves a round trip)\n"
        "  3. status – read motor states\n\n"
        "Workflow tools (most used): setup, move, status, shutdown\n"
        "Motor tools (advanced):     connect, disconnect, add_motor, set_power, set_mode\n"
        "Damiao tools:               damiao_param, damiao_dump, damiao_set_id\n"
        "System tools:               scan, calibrate, register, safety_limits, emergency_stop\n"
        "Arm tools (optional):       arm_setup, arm_move, arm_status, arm_control\n\n"
        "SAFETY: emergency_stop immediately if anything looks wrong."
    ),
)

# ---------------------------------------------------------------------------
# Register all tools
# ---------------------------------------------------------------------------

workflow.register(mcp)
motor.register(mcp)
damiao.register(mcp)
system.register(mcp)
arm.register(mcp)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    """Run the MCP server on stdio."""
    logging.basicConfig(level=logging.INFO, format="%(name)s %(levelname)s: %(message)s")
    mcp.run()
