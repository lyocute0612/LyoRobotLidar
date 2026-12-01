"""AMCL and Nav2 configuration and their isolated LiDAR and odometry relay."""

from pathlib import Path

from .ros_runtime import read_package_yaml, ros, write_yaml

def navigation(args, state):
    path = args.params
    if path is None:
        config = read_package_yaml("nav2_bringup", "params/nav2_params.yaml")
        amcl = config["amcl"]["ros__parameters"]
        amcl.update(base_frame_id=args.base_frame, robot_model_type="nav2_amcl::OmniMotionModel")
        for name in ("behavior_server", "bt_navigator"):
            config[name]["ros__parameters"]["robot_base_frame"] = args.base_frame
        for name in ("local_costmap", "global_costmap"):
            config[name][name]["ros__parameters"]["robot_base_frame"] = args.base_frame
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
    from rclpy.qos import qos_profile_sensor_data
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

    def forward_tf(message):
        transforms = [t for t in message.transforms
                      if (t.header.frame_id, t.child_frame_id) == ("odom", "laser_frame")]
        if transforms:
            tf_pub.publish(TFMessage(transforms=transforms))

    source.create_subscription(LaserScan, args.scan_topic, scan_pub.publish, qos_profile_sensor_data)
    source.create_subscription(Odometry, "/odom", odom_pub.publish, qos_profile_sensor_data)
    source.create_subscription(TFMessage, "/tf", forward_tf, qos_profile_sensor_data)
    executor = SingleThreadedExecutor(context=source_context)
    try:
        rclpy.spin(source, executor=executor)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        source.destroy_node()
        target.destroy_node()
        source_context.try_shutdown()
        target_context.try_shutdown()
