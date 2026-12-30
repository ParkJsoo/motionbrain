"""Apply a shutdown-only fix to the pinned Jazzy demo inside the build image."""
import hashlib
from pathlib import Path

if Path(__file__).resolve() != Path("/opt/office/fix_shutdown.py"):
    raise RuntimeError("Build image only")

ADAPTER = Path("/opt/ros/jazzy/lib/python3.12/site-packages/rmf_demos_fleet_adapter")


def patch(path, digest, *changes):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError(f"Review shutdown handling for updated {path}")
    source = raw.decode()
    for old, new in changes:
        if source.count(old) != 1:
            raise ValueError(f"Missing shutdown patch location in {path}")
        source = source.replace(old, new)
    if path.suffix == ".py":
        compile(source, str(path), "exec")
    path.write_text(source)


# The manager's HTTP server can exit while rclpy.spin is still blocking.
patch(ADAPTER / "fleet_manager.py", "95913d60b3c083d1313f5f482f6453fae335742a915208f7c8a414af5a876f91",
      ("""    spin_thread = threading.Thread(target=rclpy.spin, args=(fleet_manager,))""",
      """    # MotionBrain: release the ROS thread when uvicorn stops.
    def spin():
        try:
            rclpy.spin(fleet_manager)
        except rclpy.executors.ExternalShutdownException:
            pass

    spin_thread = threading.Thread(target=spin)"""),
      ("""        log_level='warning',
    )""", """        log_level='warning',
    )
    rclpy.try_shutdown()
    spin_thread.join()
    fleet_manager.destroy_node()"""))

# Once Gazebo stops, the update thread cannot wait for the next simulated tick.
patch(ADAPTER / "fleet_adapter.py", "0e10cbc258d1c0591e2c94d429e85958bc0fd3c184488165755271982c12d153",
      ("while node.get_clock().now() < next_wakeup:",
       "while rclpy.ok() and node.get_clock().now() < next_wakeup:"),
      ("""    rclpy_executor.spin()

    # Shutdown
    node.destroy_node()
    rclpy_executor.shutdown()
    rclpy.shutdown()""", """    # MotionBrain: allow the update loop to leave its clock wait.
    try:
        rclpy_executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()
    update_thread.join()
    rclpy_executor.shutdown()
    node.destroy_node()"""))

# The RViz marker nodes have no consumers in this headless image.
patch(Path("install/share/rmf_demos/common.launch.xml"),
      "aa9ec9b8a039f6baae15d16ab6b654632b952bd76a984259738628d4be8a5aaf",
      ("<!-- Visualizer -->\n  <group>",
       '<!-- MotionBrain: omit RViz publishers in headless mode -->\n  <group unless="$(var headless)">'))
