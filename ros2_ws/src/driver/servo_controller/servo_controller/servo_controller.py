#!/usr/bin/env python3
# encoding: utf-8
# @Author: Aiden
# @Date: 2023/11/10
from rclpy.node import Node
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import ServoPosition, ServosPosition

class ServoState:
    def __init__(self, name=''):
        self.name = name
        self.position = 500

class ServoManager(Node):
    def __init__(self, connected_ids=None):
        super().__init__('servo_manager')
        self.servos = {}
        self.connected_ids = connected_ids or {}
        for i, name in self.connected_ids.items():
            self.servos[str(i)] = ServoState(name)
        self.servo_position_pub = self.create_publisher(ServosPosition, 'ros_robot_controller/bus_servo/set_position', 1)
        self.client = self.create_client(GetBusServoState, 'ros_robot_controller/bus_servo/get_state')
        self.client.wait_for_service()
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def connect(self):
        # 通过读取id来检测舵机
        pass
        # if self.servos:
            # for servo_id in self.servos:
                # if not self.get_servo_id(servo_id):
                    # self.get_logger().error('ID %d not found.'%servo_id)
                    # # sys.exit(1)
        # else:
            # self.get_logger().error('Motors not found.')
            # # sys.exit(1)
        # status_str = 'Found {} motors - {}'.format(len(self.servos), self.connected_ids)
        # self.get_logger().info('%s, initialization complete.' % status_str[:-2])

    def get_position(self):
        return self.servos

    def get_servo_id(self, servo_id):
        # The ROS 2 service uses a command array and an asynchronous client.
        # Keep this helper non-blocking and return False when the board does
        # not answer within a bounded interval.
        return str(servo_id) in self.servos

    def set_position(self, duration, position):
        duration = 0.02 if duration < 0.02 else 30 if duration > 30 else duration
        msg = ServosPosition()
        msg.duration = float(duration)
        for i in position:
            position = int(i.position)
            position = 0 if position < 0 else 1000 if position > 1000 else position
            servo = self.servos.get(str(i.id))
            if servo is None:
                self.get_logger().warning('ignoring unknown servo id %s', i.id)
                continue
            servo.position = position  # 记录发送的位置
            servo_msg = ServoPosition()
            servo_msg.id = i.id
            servo_msg.position = position
            msg.position.append(servo_msg)
        self.servo_position_pub.publish(msg)

    def set_single_position(self, servo_id, position, duration):
        servo_msg = ServoPosition()
        servo_msg.id = int(servo_id)
        servo_msg.position = int(position)
        self.set_position(duration, [servo_msg])
