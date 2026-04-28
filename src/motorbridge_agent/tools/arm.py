"""Robotic arm control tools (optional – requires motorbridge-arm)."""

from __future__ import annotations

import json

from motorbridge_agent.safety import SafetyError
from motorbridge_agent.state import HAS_ARM, StateManager
from motorbridge_agent.tools._helpers import _S, ok, err

if HAS_ARM:
    from motorbridge_agent.state import _ARM_POSE_CLS


def register(mcp: object) -> None:
    if not HAS_ARM:
        return

    @mcp.tool()
    def arm_setup(config_path: str) -> str:
        """Connect a robotic arm from a YAML configuration file.

        Requires the motorbridge-arm package.

        Args:
            config_path: Path to arm YAML config.
        """
        try:
            rec = _S().create_arm(config_path)
            return ok(arm_id=rec.id, config_path=config_path)
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def arm_move(
        arm_id: str,
        action: str = "home",
        target: list[float] = [],
        x: float = 0.0, y: float = 0.0, z: float = 0.0,
        roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0,
        vlim: float = 1.0,
        joint: int = -1,
    ) -> str:
        """Move a robotic arm.

        Actions:
          "home"      → go to configured home position
          "joints"    → move to target joint angles (list[float])
          "linear"    → move end-effector in straight line to (x,y,z,roll,pitch,yaw)
          "joint"     → move single joint to target[0]
          "ik"        → compute IK without moving, returns joint angles
          "gripper_open" / "gripper_close" → operate gripper

        Args:
            arm_id: Arm to move.
            action: Movement type.
            target: Joint positions (for "joints") or [pos] (for "joint").
            x, y, z, roll, pitch, yaw: Cartesian target (for "linear"/"ik").
            vlim: Max joint velocity (rad/s).
            joint: Joint index for "joint" action.
        """
        try:
            _S().safety.require_not_estop()
            rec = _S().get_arm(arm_id)
            arm = rec.arm

            if action == "home":
                arm.home(vlim=vlim)
                return ok(action="home", arm_id=arm_id)
            elif action == "joints":
                arm.move_j(target, vlim=vlim)
                return ok(action="move_j", arm_id=arm_id, target=target)
            elif action == "linear":
                pose = _ARM_POSE_CLS(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw)
                arm.move_l(pose, vlim=vlim)
                return ok(action="move_l", arm_id=arm_id)
            elif action == "joint":
                arm.move_joint(joint, target[0], vlim=vlim)
                return ok(action="move_joint", arm_id=arm_id, joint=joint)
            elif action == "ik":
                pose = _ARM_POSE_CLS(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw)
                q = arm.solve_ik(pose)
                return json.dumps({"arm_id": arm_id,
                                   "joint_positions_rad": [round(v, 6) for v in q]})
            elif action == "gripper_open":
                arm.gripper_open(vlim=vlim)
                return ok(action="gripper_open", arm_id=arm_id)
            elif action == "gripper_close":
                arm.gripper_close(vlim=vlim)
                return ok(action="gripper_close", arm_id=arm_id)
            else:
                return err(f"Unknown action '{action}'. Use: home, joints, linear, joint, ik, gripper_open, gripper_close")
        except SafetyError as exc:
            return err(f"SAFETY: {exc}")
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def arm_status(arm_id: str) -> str:
        """Get arm state: run state, joint positions/velocities/torques, end-effector pose.

        Args:
            arm_id: Arm to query.
        """
        try:
            rec = _S().get_arm(arm_id)
            arm = rec.arm
            arm.refresh_state()
            positions = arm.get_joint_positions()
            velocities = arm.get_velocities()
            torques = arm.get_torques()
            pose = arm.get_pose()
            return json.dumps({
                "arm_id": arm_id,
                "joints": [
                    {"pos_rad": round(p, 6), "vel_rad_s": round(v, 6), "torq_nm": round(t, 6)}
                    for p, v, t in zip(positions, velocities, torques)
                ],
                "pose": {"x": round(pose.x, 6), "y": round(pose.y, 6), "z": round(pose.z, 6),
                         "roll": round(pose.roll, 6), "pitch": round(pose.pitch, 6),
                         "yaw": round(pose.yaw, 6)},
            })
        except Exception as exc:
            return err(str(exc))

    @mcp.tool()
    def arm_control(
        arm_id: str,
        action: str = "enable",
    ) -> str:
        """Enable, disable, or emergency-stop an arm.

        Args:
            arm_id: Arm to control.
            action: "enable", "disable", "estop", or "disconnect".
        """
        try:
            rec = _S().get_arm(arm_id)
            if action == "enable":
                rec.arm.enable()
            elif action == "disable":
                rec.arm.disable()
            elif action == "estop":
                rec.arm.estop()
            elif action == "disconnect":
                _S().remove_arm(arm_id)
            else:
                return err(f"Unknown action '{action}'. Use: enable, disable, estop, disconnect")
            return ok(action=action, arm_id=arm_id)
        except Exception as exc:
            return err(str(exc))
