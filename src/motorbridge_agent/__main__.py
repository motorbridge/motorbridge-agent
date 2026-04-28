"""CLI entry point for motorbridge-agent MCP server."""

import sys


def main() -> None:
    """Start the motorbridge-agent MCP server (stdio transport).

    Flags:
      --demo   Use simulated hardware (no CAN bus needed).
    """
    if "--demo" in sys.argv:
        from motorbridge_agent.state import enable_demo_mode

        enable_demo_mode()

    from motorbridge_agent.server import mcp

    mcp.run()


if __name__ == "__main__":
    main()
