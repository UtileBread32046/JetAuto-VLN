#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import math
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from controller import mecanum
from ros_robot_controller_msgs.msg import MotorsState, SetBusServoState
from geometry_msgs.msg import Pose2D, Pose, Twist, PoseWithCovarianceStamped

def parse_motor_ids(value):
    raw = value if isinstance(value, (list, tuple)) else str(value or '').replace(';', ',').split(',')
    result = []
    for item in raw:
        try:
            motor_id = int(str(item).strip())
        except (TypeError, ValueError):
            continue
        if 1 <= motor_id <= 4:
            result.append(motor_id)
    return tuple(sorted(set(result)))

ODOM_POSE_COVARIANCE = list(map(float, 
                        [1e-3, 0, 0, 0, 0, 0, 
                        0, 1e-3, 0, 0, 0, 0,
                        0, 0, 1e6, 0, 0, 0,
                        0, 0, 0, 1e6, 0, 0,
                        0, 0, 0, 0, 1e6, 0,
                        0, 0, 0, 0, 0, 1e3]))

ODOM_POSE_COVARIANCE_STOP = list(map(float, 
                            [1e-9, 0, 0, 0, 0, 0, 
                             0, 1e-3, 1e-9, 0, 0, 0,
                             0, 0, 1e6, 0, 0, 0,
                             0, 0, 0, 1e6, 0, 0,
                             0, 0, 0, 0, 1e6, 0,
                             0, 0, 0, 0, 0, 1e-9]))

ODOM_TWIST_COVARIANCE = list(map(float, 
                        [1e-3, 0, 0, 0, 0, 0, 
                         0, 1e-3, 0, 0, 0, 0,
                         0, 0, 1e6, 0, 0, 0,
                         0, 0, 0, 1e6, 0, 0,
                         0, 0, 0, 0, 1e6, 0,
                         0, 0, 0, 0, 0, 1e3]))

ODOM_TWIST_COVARIANCE_STOP = list(map(float, 
                            [1e-9, 0, 0, 0, 0, 0, 
                              0, 1e-3, 1e-9, 0, 0, 0,
                              0, 0, 1e6, 0, 0, 0,
                              0, 0, 0, 1e6, 0, 0,
                              0, 0, 0, 0, 1e6, 0,
                              0, 0, 0, 0, 0, 1e-9]))

def rpy2qua(roll, pitch, yaw):
    cy = math.cos(yaw*0.5)
    sy = math.sin(yaw*0.5)
    cp = math.cos(pitch*0.5)
    sp = math.sin(pitch*0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    
    q = Pose()
    q.orientation.w = cy * cp * cr + sy * sp * sr
    q.orientation.x = cy * cp * sr - sy * sp * cr
    q.orientation.y = sy * cp * sr + cy * sp * cr
    q.orientation.z = sy * cp * cr - cy * sp * sr
    return q.orientation

def qua2rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(2 * (w * y - x * z))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (z * z + y * y))
  
    return roll, pitch, yaw

class Controller(Node):
    
    def __init__(self, name):
        super().__init__(name)

        self.x = 0.0
        self.y = 0.0
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0
        self.pose_yaw = 0
        self.last_time = None
        # 11-26 安全兜底: 上位机失联/气囊死亡/软件卡死时, cmd_vel 指令流断
        # >0.5s 自动刹停 (旧行为: 最后一条速度指令被 MCU 永久执行 = 车停不下来)
        self.last_cmd_time = time.monotonic()
        self.create_timer(0.1, self.cmd_vel_watchdog)

        # 声明参数
        self.declare_parameter('pub_odom_topic', True)
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('linear_correction_factor', 1.00)
        self.declare_parameter('angular_correction_factor', 1.00)
        self.declare_parameter('machine_type', os.environ.get('MACHINE_TYPE', 'JetAuto'))
        self.declare_parameter('disabled_motor_ids', os.environ.get('DISABLED_MOTOR_IDS', '1'))
        
        self.pub_odom_topic = self.get_parameter('pub_odom_topic').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        
        self.linear_factor = self.get_parameter('linear_correction_factor').value
        self.angular_factor = self.get_parameter('angular_correction_factor').value
        self.machine_type = self.get_parameter('machine_type').value
        self.disabled_motor_ids = parse_motor_ids(self.get_parameter('disabled_motor_ids').value)
        self.mecanum = mecanum.MecanumChassis(
            wheelbase=0.216, track_width=0.195, wheel_diameter=0.097,
            disabled_motor_ids=self.disabled_motor_ids)
        self.get_logger().warn('disabled motor IDs: %s' % (self.disabled_motor_ids or 'none'))

        self.clock = self.get_clock() 
        if self.pub_odom_topic:
            # self.odom_broadcaster = tf2_ros.TransformBroadcaster(self)  # 定义TF变换广播者
            # self.odom_trans = TransformStamped()
            # self.odom_trans.header.frame_id = self.odom_frame_id
            # self.odom_trans.child_frame_id = self.base_frame_id
            
            self.odom = Odometry()
            self.odom.header.frame_id = self.odom_frame_id
            self.odom.child_frame_id = self.base_frame_id
            
            self.odom.pose.covariance = ODOM_POSE_COVARIANCE
            self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
            
            self.odom_pub = self.create_publisher(Odometry, 'odom_raw', 1)
            self.dt = 0.02
            self.create_timer(self.dt, self.publish_odom)
        self.get_logger().info('\033[1;32m%f %f\033[0m' % (self.linear_factor, self.angular_factor))
        self.motor_pub = self.create_publisher(MotorsState, 'ros_robot_controller/set_motor', 1)
        self.servo_state_pub = self.create_publisher(SetBusServoState, 'ros_robot_controller/bus_servo/set_state', 1)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'set_pose', 1)
        self.create_subscription(Pose2D, 'set_odom', self.set_odom, 1)
        # The velocity mux is the only upstream owner of this topic.  Keeping
        # direct subscriptions here allowed navigation, teleop, and diagnostics
        # to race each other and write the motor board in callback order.
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.create_service(Trigger, 'controller/load_calibrate_param', self.load_calibrate_param)

        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def load_calibrate_param(self, request, response):
        self.linear_factor = self.get_parameter('linear_correction_factor').value or 1.00
        self.angular_factor = self.get_parameter('angular_correction_factor').value or 1.00
        self.get_logger().info('\033[1;32m%s\033[0m' % 'load_calibrate_param')

        response.success = True
        return response

    def set_odom(self, msg):
        self.odom = Odometry()
        self.odom.header.frame_id = self.odom_frame_id
        self.odom.child_frame_id = self.base_frame_id
        
        self.odom.pose.covariance = ODOM_POSE_COVARIANCE
        self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
        self.odom.pose.pose.position.x = msg.x
        self.odom.pose.pose.position.y = msg.y
        self.pose_yaw = msg.theta
        self.odom.pose.pose.orientation = rpy2qua(0, 0, self.pose_yaw)
        
        self.linear_x = 0
        self.linear_y = 0
        self.angular_z = 0
        
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = self.odom_frame_id
        pose.header.stamp = self.clock.now().to_msg()
        pose.pose.pose = self.odom.pose.pose
        pose.pose.covariance = ODOM_POSE_COVARIANCE
        self.pose_pub.publish(pose)

    def cmd_vel_watchdog(self):
        # 非零速度状态下 0.5s 没有新 cmd_vel → 自动刹停 (零速发 MCU + 状态归零)
        if (self.linear_x or self.linear_y or self.angular_z) and \
                time.monotonic() - self.last_cmd_time > 0.5:
            self.get_logger().warn('cmd_vel 失联>0.5s, 自动刹停')
            speeds = self.mecanum.set_velocity(0.0, 0.0, 0.0)
            self.motor_pub.publish(speeds)
            self.linear_x = self.linear_y = self.angular_z = 0.0

    def cmd_vel_callback(self, msg):
        # msg.linear.x *= self.linear_factor
        # msg.linear.y *= self.linear_factor
        # msg.angular.z *= self.angular_factor
        self.linear_x = msg.linear.x
        self.linear_y = msg.linear.y

        self.angular_z = msg.angular.z
        self.last_cmd_time = time.monotonic()
        speeds = self.mecanum.set_velocity(self.linear_x, self.linear_y, self.angular_z)
        self.motor_pub.publish(speeds)

    def publish_odom(self):
        """Integrate the selected velocity and publish one odometry sample.

        This runs in the ROS executor instead of a detached thread. That keeps
        shutdown deterministic and prevents concurrent mutation of pose state.
        """
        now = time.monotonic()
        if self.last_time is None:
            dt = 0.0
        else:
            dt = min(max(now - self.last_time, 0.0), 0.2)
        self.last_time = now
        self.odom.header.stamp = self.clock.now().to_msg()

        self.x += math.cos(self.pose_yaw) * self.linear_x * dt - math.sin(self.pose_yaw) * self.linear_y * dt
        self.y += math.sin(self.pose_yaw) * self.linear_x * dt + math.cos(self.pose_yaw) * self.linear_y * dt
        self.odom.pose.pose.position.x = self.linear_factor * self.x
        self.odom.pose.pose.position.y = self.linear_factor * self.y
        self.odom.pose.pose.position.z = 0.0
        self.pose_yaw += self.angular_factor * self.angular_z * dt
        self.odom.pose.pose.orientation = rpy2qua(0.0, 0.0, self.pose_yaw)
        self.odom.twist.twist.linear.x = self.linear_x
        self.odom.twist.twist.linear.y = self.linear_y
        self.odom.twist.twist.angular.z = self.angular_z

        if self.linear_x == 0 and self.linear_y == 0 and self.angular_z == 0:
            self.odom.pose.covariance = ODOM_POSE_COVARIANCE_STOP
            self.odom.twist.covariance = ODOM_TWIST_COVARIANCE_STOP
        else:
            self.odom.pose.covariance = ODOM_POSE_COVARIANCE
            self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
        self.odom_pub.publish(self.odom)

def main(args=None):
    rclpy.init(args=args)
    node = Controller('odom_publisher')
    try:
        rclpy.spin(node)
    finally:
        node.motor_pub.publish(node.mecanum.set_velocity(0.0, 0.0, 0.0))
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
