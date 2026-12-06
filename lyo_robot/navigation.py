"""AMCL and Nav2 configuration and their isolated LiDAR and odometry relay."""

import json
from pathlib import Path

from .microros_odometry import MICROROS_BASE
from .ros_runtime import read_package_yaml, ros, write_yaml

# Measured outline in metres. The chassis is provisionally centred on the wheel rectangle.
MICROROS_FOOTPRINT = ((.12, .135), (-.12, .135), (-.12, -.135), (.12, -.135))


def navigation(args, state):
    path = args.params
    if path is None:
        config = read_package_yaml("nav2_bringup", "params/nav2_params.yaml")
        amcl = config["amcl"]["ros__parameters"]
        amcl.update(base_frame_id=args.base_frame, robot_model_type="nav2_amcl::OmniMotionModel")
        for name in ("behavior_server", "bt_navigator"):
            config[name]["ros__parameters"]["robot_base_frame"] = args.base_frame
        simulate_motion = getattr(args, "sim_motion", False)
        real_chassis = args.base_frame == MICROROS_BASE and not simulate_motion
        for name in ("local_costmap", "global_costmap"):
            costmap = config[name][name]["ros__parameters"]
            costmap["robot_base_frame"] = args.base_frame
            if real_chassis:
                costmap.pop("robot_radius", None)
                costmap["footprint"] = json.dumps(MICROROS_FOOTPRINT)
            elif simulate_motion:
                from .simulation import ROBOT_RADIUS

                costmap["robot_radius"] = ROBOT_RADIUS
        if real_chassis:
            follow = config["controller_server"]["ros__parameters"]["FollowPath"]
            follow["critics"] = ["ObstacleFootprint" if critic == "BaseObstacle" else critic
                                 for critic in follow["critics"]]
            if "BaseObstacle.scale" in follow:
                follow["ObstacleFootprint.scale"] = follow.pop("BaseObstacle.scale")
        if simulate_motion or getattr(args, "bounded_drive", False):
            from .drive import MAX_LINEAR, MAX_ROTATION

            linear_limit = .08 if getattr(args, "bounded_drive", False) else MAX_LINEAR
            amcl.update(update_min_a=.10, update_min_d=.06)
            controller = config["controller_server"]["ros__parameters"]
            controller["min_y_velocity_threshold"] = .001
            controller["progress_checker"]["required_movement_radius"] = .12
            controller["general_goal_checker"]["xy_goal_tolerance"] = .17
            controller["FollowPath"].update(max_vel_x=linear_limit, min_vel_y=-.08, max_vel_y=.08,
                                            acc_lim_y=.5, decel_lim_y=-.5,
                                            max_speed_xy=linear_limit, max_vel_theta=MAX_ROTATION,
                                            xy_goal_tolerance=.14, trans_stopped_velocity=.02, vy_samples=9)
            config["velocity_smoother"]["ros__parameters"].update(
                max_velocity=[linear_limit, .08, MAX_ROTATION],
                min_velocity=[-linear_limit, -.08, -MAX_ROTATION],
                velocity_timeout=.25,
                max_accel=[.5, .5, 1.],
                max_decel=[-.5, -.5, -1.],
            )
        if args.initial_pose:
            x, y, yaw = args.initial_pose
            amcl.update(set_initial_pose=True, initial_pose={"x": x, "y": y, "z": 0.0, "yaw": yaw})
        path = write_yaml(state, "nav2-bench.yaml", config)
    launch = "localization_launch.py" if args.mode == "amcl" else "bringup_launch.py"
    return ros("launch", "nav2_bringup", launch, "use_sim_time:=False", "use_composition:=False",
               f"map:={args.map.resolve()}", f"params_file:={Path(path).resolve()}")


def navigation_relay(args):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage

    if args.domain == args.destination_domain:
        raise ValueError("Navigation must use a separate ROS domain from mapping.")
    source_context, target_context = Context(), Context()
    rclpy.init(context=source_context, domain_id=args.domain)
    rclpy.init(context=target_context, domain_id=args.destination_domain)
    source = rclpy.create_node("x3_navigation_source", context=source_context)
    target = rclpy.create_node("x3_navigation_inputs", context=target_context)
    scan_pub = target.create_publisher(LaserScan, "/scan", 8)
    odom_pub = target.create_publisher(Odometry, "/odom", 8)
    tf_pub = target.create_publisher(TFMessage, "/tf", 10)
    base = args.base_frame

    def forward_tf(message):
        transforms = [t for t in message.transforms
                      if (t.header.frame_id, t.child_frame_id) == ("odom", base)]
        if transforms:
            tf_pub.publish(TFMessage(transforms=transforms))

    if base != "laser_frame":
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        mount_pub = target.create_publisher(TFMessage, "/tf_static", static_qos)

        def forward_mount(message):
            transforms = [t for t in message.transforms
                          if (t.header.frame_id, t.child_frame_id) == (base, "laser_frame")]
            if transforms:
                mount_pub.publish(TFMessage(transforms=transforms))

        source.create_subscription(TFMessage, "/tf_static", forward_mount, static_qos)

    source.create_subscription(LaserScan, args.scan_topic, scan_pub.publish, qos_profile_sensor_data)
    source.create_subscription(Odometry, "/odom", odom_pub.publish, qos_profile_sensor_data)
    source.create_subscription(TFMessage, "/tf", forward_tf, qos_profile_sensor_data)
    executor = SingleThreadedExecutor(context=source_context)
    motion_executor = None
    if getattr(args, "sim_motion", False):
        from geometry_msgs.msg import Twist

        from .drive import command_qos, drive_topic
        publisher = source.create_publisher(Twist, drive_topic("sim", "nav_velocity"), command_qos())
        target.create_subscription(Twist, "/cmd_vel", publisher.publish, qos_profile_sensor_data)
        motion_executor = SingleThreadedExecutor(context=target_context)
        motion_executor.add_node(target)
    try:
        if motion_executor is None:
            rclpy.spin(source, executor=executor)
        else:
            executor.add_node(source)
            while source_context.ok() and target_context.ok():
                executor.spin_once(timeout_sec=.025)
                motion_executor.spin_once(timeout_sec=0)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if motion_executor is not None:
            motion_executor.shutdown()
        source.destroy_node()
        target.destroy_node()
        source_context.try_shutdown()
        target_context.try_shutdown()
