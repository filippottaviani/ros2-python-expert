# ROS 2 Python (`rclpy`) Debugging Playbook

Quick decision table for broken nodes. Start with the symptom, run the command, apply the fix.

| Symptom | First command | Likely cause & fix |
| :--- | :--- | :--- |
| Subscriber receives nothing | `ros2 topic info -v <topic>` | QoS mismatch (`BEST_EFFORT` pub vs `RELIABLE` sub, or `VOLATILE` pub vs `TRANSIENT_LOCAL` sub). Match the publisher profile; pass explicit `qos_profile` to `message_filters.Subscriber`. |
| Callback / service call hangs or deadlocks | `ros2 node info <node>` + inspect callback groups | Blocking call (`sleep`, `call()`, `wait_for_service()`, `spin_until_future_complete()`) inside a callback, or `await client.call_async()` sharing a `MutuallyExclusiveCallbackGroup` with its client. Move to `call_async` + `ReentrantCallbackGroup` under `MultiThreadedExecutor`. |
| Service timeout never clears / memory grows | Inspect pending futures | Missing `future.cancel()` **and** `client.remove_pending_request(future)` on timeout, or using `get_clock().now()` while sim clock is paused (use `time.monotonic()` for RPC timeouts). |
| `TF2` missing or blocking | `ros2 run tf2_ros tf2_echo <target> <source>` | Calling `lookup_transform` with a non-zero timeout in a callback. Use `rclpy.time.Time()`, `timeout=Duration(seconds=0.0)`, catch `TransformException`, log with `throttle_duration_sec=2.0`. |
| Lifecycle node re-activates after manual `deactivate` | `ros2 lifecycle get <node>` | `OnStateTransition` omits `start_state='configuring'`, so `active -> inactive` retriggers auto-activation. Add `start_state='configuring'`. |
| Lifecycle node stays `unconfigured` | `ros2 lifecycle list <node>` | Launch file never emitted `TRANSITION_CONFIGURE` / `TRANSITION_ACTIVATE` (see `templates/modular_launch.py`). |
| Node name is `/robot_0/robot_0/node` | `ros2 node list` | `namespace=` was passed to a node already inside `GroupAction` + `PushRosNamespace`. Remove `namespace=` (or pass `namespace=''` on `LifecycleNode`). |
| YAML parameter override is ignored | `ros2 param dump <node>` | `/**` appears **after** the node-specific block. In ROS 2 YAML the later entry wins, so put `/**` first (`templates/default_params.yaml`). |
| `ros2 run <pkg> <node>` says "No executable found" | Check `install/<pkg>/lib/<pkg>` | Missing `setup.cfg` (`script_dir`/`install_scripts`), missing `entry_points`, or forgot to rebuild after editing `setup.py`. |
| `colcon test` passes on Humble, fails on Jazzy | `colcon test-result --verbose` | Jazzy's `ament_flake8` enforces single quotes, google-style import sorting, docstrings, and 99-column limit. |
| Test fails with `AttributeError: __enter__` | Check test spin call | `rclpy.spin_once(node)` called with a custom `rclpy.Context()`. Spin with the default context (`rclpy.init()`) or bind an explicit executor. |
| `rosbag2_py.TopicMetadata` raises `TypeError` | Check `ROS_DISTRO` | Jazzy+ requires `id`; Humble rejects it. See `_topic_metadata()` in `templates/advanced_perception_recorder_node.py`. |
