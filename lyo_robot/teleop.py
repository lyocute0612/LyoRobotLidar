"""Gamepad setup and the isolated test velocity channel."""

from .ros_runtime import ros, write_yaml
from .topics import JOY, JOY_VELOCITY

def gamepad(args, state):
    config = write_yaml(state, "gamepad.yaml", {
        "x3_gamepad_teleop": {"ros__parameters": {
            "require_enable_button": True, "enable_button": 9, "enable_turbo_button": -1,
            "axis_linear": {"x": 1, "y": 0}, "scale_linear": {"x": 0.20, "y": 0.16},
            "axis_angular": {"yaw": 2}, "scale_angular": {"yaw": 0.55},
        }},
    })
    converter = ros("run", "teleop_twist_joy", "teleop_node", "--ros-args",
                    "-r", "__node:=x3_gamepad_teleop", "--params-file", config,
                    "-r", f"joy:={JOY}", "-r", f"cmd_vel:={JOY_VELOCITY}")
    controller = ros("run", "joy", "game_controller_node", "--ros-args",
                     "-p", f"device_id:={args.device}", "-p", "deadzone:=0.12",
                     "-p", "autorepeat_rate:=20.0", "-r", f"joy:={JOY}")
    return [converter] if args.no_device else [converter, controller]
