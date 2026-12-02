#!/usr/bin/env python3

from random import uniform , randint

import rclpy
from rclpy.node import Node
from stm32_controller import STM32Controller
from math import pi as PI


class StmCommandNode(Node):
    """Send random Commands to the STM32 and exit.

    Usage:
        ros2 run avoidance_system stm_command
    """

    def __init__(self):
        super().__init__('stm_command')

        self.idle = 1

        self.stm = STM32Controller(rclpy_node=self)

        self.create_timer(1.0, self.send_command)
        self.get_logger().info('stm_command ready, waiting for /navigation service...')

    def send_command(self):
        if self.idle == 0 :
            return
        c= randint(0,1)
        if c == 0 :
            z = randint(0,360)
            z = degtorad(z)
            self.stm.send_command(c,z)
        else :
            x = uniform(0.0,3.0) 
            y = uniform(0.0,2.0)
            self.stm.send_command(c,x,y)
        self.idle = 0
        self.stm.wait_for_completion()
        self.idle = 1

def degtorad(deg):
    return deg * PI / 180.0        


def main(args=None):
    rclpy.init(args=args)
    node = StmCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('stm_command shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()