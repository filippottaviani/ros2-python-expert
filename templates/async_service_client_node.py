"""Async service client template using await client.call_async() without deadlocks."""
import sys

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class AsyncAwaitClientNode(Node):
    """Demonstrate awaiting call_async() safely from a timer or subscription callback."""

    def __init__(self) -> None:
        super().__init__('async_await_client_node')

        self._caller_group = MutuallyExclusiveCallbackGroup()
        # Client MUST NOT share a MutuallyExclusiveCallbackGroup with the awaiting callback.
        self._client_group = ReentrantCallbackGroup()

        self._validate_client = self.create_client(
            SetBool,
            'validate',
            callback_group=self._client_group,
        )
        self._result_pub = self.create_publisher(String, 'command_result', 10)
        self._cmd_sub = self.create_subscription(
            String,
            'command',
            self._on_command,
            10,
            callback_group=self._caller_group,
        )
        self.get_logger().info('AsyncAwaitClientNode initialized.')

    async def _on_command(self, msg: String) -> None:
        """Validate command asynchronously using await without blocking the executor."""
        out = String()
        if not self._validate_client.service_is_ready():
            out.data = 'ERROR: validate service unavailable'
            self._result_pub.publish(out)
            return

        req = SetBool.Request()
        req.data = msg.data == 'go'
        try:
            response = await self._validate_client.call_async(req)
            out.data = response.message if response is not None else 'ERROR: empty response'
        except Exception as exc:
            out.data = f'ERROR: {exc}'
        self._result_pub.publish(out)


def main(args: list[str] | None = None) -> None:
    """Entry point for the async await service client node."""
    rclpy.init(args=args)
    node = AsyncAwaitClientNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main(sys.argv)
