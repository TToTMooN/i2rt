"""Run the YAM robot in simulation with a web-based 3D viewer.

Fully headless — no display needed. Open http://<host>:8080 in any browser.

Usage:
    # MuJoCo sim with C++ runtime (recommended)
    I2RT_BACKEND=cpp python examples/sim_with_viewer.py

    # Pure MuJoCo sim (SimRobot, no C++ runtime)
    python examples/sim_with_viewer.py --sim

    # Remote
    ssh robot-machine "cd /path/to/i2rt && I2RT_BACKEND=cpp python examples/sim_with_viewer.py"
    # Then open http://robot-machine:8080
"""

import argparse
import logging
import os

from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType
from i2rt.utils.viser_control_interface import ViserControlInterface


def main() -> None:
    parser = argparse.ArgumentParser(description="Sim robot with web viewer")
    parser.add_argument("--arm", default="yam", choices=[a.value for a in ArmType])
    parser.add_argument("--gripper", default="linear_4310", choices=[g.value for g in GripperType])
    parser.add_argument("--sim", action="store_true",
                        help="Use pure MuJoCo sim (SimRobot). Without this flag, "
                             "uses C++ runtime with in-process MuJoCo physics.")
    parser.add_argument("--channel", default=None,
                        help="CAN channel. Default: 'sim' for C++ backend, ignored for --sim.")
    parser.add_argument("--port", type=int, default=8080, help="Viser web server port")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO)

    arm_type = ArmType.from_string_name(args.arm)
    gripper_type = GripperType.from_string_name(args.gripper)

    if args.sim:
        # Pure MuJoCo sim — no C++ runtime.
        channel = "can0"  # ignored when sim=True
        sim = True
    else:
        # C++ runtime with in-process MuJoCo physics.
        if not os.environ.get("I2RT_BACKEND"):
            os.environ["I2RT_BACKEND"] = "cpp"
        channel = args.channel or "sim"
        sim = False

    print(f"Initializing: arm={args.arm}, gripper={args.gripper}, sim={sim}, channel={channel}")

    robot = get_yam_robot(
        channel=channel,
        arm_type=arm_type,
        gripper_type=gripper_type,
        sim=sim,
    )

    print(f"Robot ready: {type(robot).__name__}, {robot.num_dofs()} DOFs")
    print(f"Open http://0.0.0.0:{args.port} in your browser")

    viewer = ViserControlInterface.from_robot(robot, port=args.port)
    try:
        viewer.run()
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()


if __name__ == "__main__":
    main()
