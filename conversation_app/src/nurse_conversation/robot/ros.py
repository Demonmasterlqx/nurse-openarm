"""rclpy in its own thread.  Coupling: ROS 2 Jazzy.

Only robot/ imports rclpy or openarm_control_msgs. The rest of the app sees
MotionClient and StateClient through ports.MotionPort / ports.RobotStatePort.
"""

import asyncio
from threading import Thread

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


class RosBridge:
    """Owns rclpy.init(), one node `nurse_conversation` and a
    SingleThreadedExecutor spinning in a daemon thread.

    `to_loop(fn, *args)` schedules fn on the asyncio loop
    (loop.call_soon_threadsafe); ROS callbacks use it for every hand-over.
    `future(ros_future)` wraps an rclpy future as an awaitable asyncio future.
    """

    def __init__(self, loop: asyncio.AbstractEventLoop) -> None:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.loop = loop
        self._node = rclpy.create_node("nurse_conversation")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self._node)
        self.thread = Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    @property
    def node(self):
        return self._node

    def to_loop(self, fn, *args) -> None:
        self.loop.call_soon_threadsafe(fn, *args)

    def future(self, ros_future) -> asyncio.Future:
        result = self.loop.create_future()

        def complete(source):
            if result.done():
                return
            if source.cancelled():
                result.cancel()
            elif (error := source.exception()) is not None:
                result.set_exception(error)
            else:
                result.set_result(source.result())

        ros_future.add_done_callback(lambda f: self.to_loop(complete, f))
        result.add_done_callback(lambda f: ros_future.cancel() if f.cancelled() else None)
        return result

    def shutdown(self) -> None:
        self.executor.shutdown()
        self.thread.join()
        self._node.destroy_node()
        rclpy.shutdown()
