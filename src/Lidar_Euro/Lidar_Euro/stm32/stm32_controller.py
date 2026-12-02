#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import threading
import time
from navigation_interfaces.srv import Command
from geometry_msgs.msg import Vector3
from std_msgs.msg import Bool


class STM32Controller:
    """
    Shared client for the STM32 '/navigation' service.

    Command service:

        float32 arg1
        float32 arg2
        float32 arg3
        float32 arg4
        float32 arg5
        float32 arg6
        float32 arg7
        float32 arg8
        float32 arg9
        float32 arg10

        ---

        bool result

    All commands return a single bool:
        True  -> STM32 returned result=True
        False -> service unavailable, timeout, error, or result=False
    """

    def __init__(self, rclpy_node=None, node_name='robot_stm32',
                 completion_grace=2.0):

        if rclpy_node is not None:
            self._node = rclpy_node
            self.owns_node = False
        else:
            self._node = Node(node_name)
            self.owns_node = True

        self.navi_client = self._node.create_client(Command,'/navigation')
        self.odometry = self._node.create_subscription(Vector3,'/stm/odometry',self.odometry_callback,10)
        self.is_done_sub = self._node.create_subscription(Bool,'/is_done',self.is_done_callback,10)

        self.is_done_event = threading.Event()
        # /is_done is a heartbeat: it publishes False while movement is in progress
        # and True whenever the robot is idle/done. When the robot is stationary
        # (e.g. while scanning), it continuously publishes True.
        # Without tracking the lifecycle, a stale True received right as a new
        # command is sent will satisfy _wait_for_completion instantly.
        # We only accept a completion if we first observed the robot moving
        # (msg.data == False), or after a grace period for zero-motion/instant moves.
        self._done_lock = threading.Lock()
        self._saw_busy = False
        self._command_sent_at = 0.0
        self.completion_grace = completion_grace

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

        self.get_logger().info(
            'STM32 Controller initialized (service: /navigation)'
        )

    def get_logger(self):
        return self._node.get_logger()

    def is_done_callback(self, msg):
        with self._done_lock:
            if not msg.data:
                # False heartbeat => robot is actively executing the command.
                # Invalidate any stale True and record that we saw movement.
                self._saw_busy = True
                self.is_done_event.clear()
            elif (self._saw_busy
                  or (time.monotonic() - self._command_sent_at) >= self.completion_grace):
                # True heartbeat => movement complete, or grace timeout elapsed
                # for zero-distance/instant moves.
                self.is_done_event.set()
            # else: stale True heartbeat from before the movement started -> ignore


    # ---------------------------------------------------------
    # ODOMETRY
    # ---------------------------------------------------------

    def odometry_callback(self, msg):
        self.x = msg.x
        self.y = msg.y
        self.z = msg.z

    # ---------------------------------------------------------
    # RAW SERVICE COMMAND
    # ---------------------------------------------------------

    def send_command(
        self,
        arg1,
        arg2=0.0,
        arg3=0.0,
        arg4=0.0,
        arg5=0.0,
        arg6=0.0,
        arg7=0.0,
        arg8=0.0,
        arg9=0.0,
        arg10=0.0,
        timeout=10.0
    ):
        """
        Send a command to the STM32.

        Returns:
            bool:
                True  -> STM32 response.result is True
                False -> failure or response.result is False
        """

        with self._done_lock:
            self._saw_busy = False
            self._command_sent_at = time.monotonic()
            self.is_done_event.clear()

        if not self.navi_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(
                'STM32 service not available'
            )
            return False

        request = Command.Request()

        request.arg1 = arg1
        request.arg2 = arg2
        request.arg3 = arg3
        request.arg4 = arg4
        request.arg5 = arg5
        request.arg6 = arg6
        request.arg7 = arg7
        request.arg8 = arg8
        request.arg9 = arg9
        request.arg10 = arg10

        self.get_logger().info(
            'Sending STM32: '
            'arg1=%.0f arg2=%.2f arg3=%.2f arg4=%.2f'
            % (arg1, arg2, arg3, arg4)
        )

        future = self.navi_client.call_async(request)

        # Update sent timestamp right when request is dispatched
        with self._done_lock:
            self._command_sent_at = time.monotonic()

        response = self._wait_for_future(future, timeout)

        if response is None:
            return False

        self.get_logger().info(
            'STM32 response: result=%s' % response.result
        )

        return bool(response.result)

    # ---------------------------------------------------------
    # WAIT_FPR_COMPLETION
    # ---------------------------------------------------------
    def _wait_for_completion(self, timeout=30.0):
        self.get_logger().info('stm_command ready, waiting for completion ...')
        if not self.is_done_event.wait(timeout=timeout):
            self.get_logger().error(
                'STM32 completion timeout after %.1fs (no /is_done received)'
                % timeout
            )
            return False
        self.get_logger().info('finished')
        with self._done_lock:
            self._saw_busy = False
        self.is_done_event.clear()
        return True

def main(args=None):

    rclpy.init(args=args)

    node = Node('robot_stm32')

    controller = STM32Controller(
        rclpy_node=node
    )

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        controller.get_logger().info(
            'STM32 Controller shutting down...'
        )

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()