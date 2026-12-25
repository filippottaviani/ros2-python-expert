"""PointCloud2 template using read_points_numpy and a bounded worker thread."""
import queue
import sys
import threading

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64


class PointCloudWorkerNode(Node):
    """Process PointCloud2 messages off the executor thread using vectorized numpy."""

    def __init__(self) -> None:
        super().__init__('pointcloud_worker_node')

        self._stop_event = threading.Event()
        self._work_queue: queue.Queue[PointCloud2] = queue.Queue(maxsize=1)

        self._min_z_pub = self.create_publisher(Float64, 'lidar/min_z', 10)
        self._cloud_sub = self.create_subscription(
            PointCloud2,
            'lidar/points',
            self._on_cloud,
            qos_profile_sensor_data,
        )
        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()
        self.get_logger().info('PointCloudWorkerNode initialized.')

    def _on_cloud(self, msg: PointCloud2) -> None:
        """Keep only the newest cloud so the executor never queues stale frames."""
        try:
            self._work_queue.put_nowait(msg)
        except queue.Full:
            try:
                self._work_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._work_queue.put_nowait(msg)
            except queue.Full:
                pass

    def _worker_loop(self) -> None:
        """Extract XYZ with read_points_numpy and publish the minimum Z value."""
        while not self._stop_event.is_set():
            try:
                cloud = self._work_queue.get(timeout=0.1)
            except queue.Empty:
                continue

            points = point_cloud2.read_points_numpy(
                cloud,
                field_names=['x', 'y', 'z'],
                skip_nans=True,
            )
            if points.size == 0:
                continue
            out = Float64()
            out.data = float(np.min(points[:, 2]))
            self._min_z_pub.publish(out)

    def destroy_node(self) -> None:
        """Stop the background worker before tearing down the node."""
        self._stop_event.set()
        self._worker.join(timeout=1.0)
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    """Entry point for the PointCloud2 worker node."""
    rclpy.init(args=args)
    node = PointCloudWorkerNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main(sys.argv)
