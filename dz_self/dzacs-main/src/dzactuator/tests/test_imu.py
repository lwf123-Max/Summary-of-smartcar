#!/usr/bin/env python
import rospy
from sensor_msgs.msg import Imu
from tf.transformations import euler_from_quaternion

def imu_callback(msg):
    quaternion = (
        msg.orientation.x,
        msg.orientation.y,
        msg.orientation.z,
        msg.orientation.w
    )
    roll, pitch, yaw = euler_from_quaternion(quaternion)
    rospy.loginfo("IMU Orientation (Euler Angles): Roll: {:.2f}, Pitch: {:.2f}, Yaw: {:.2f}".format(
        roll * 180.0 / 3.14159, pitch * 180.0 / 3.14159, yaw * 180.0 / 3.14159
    ))

def main():
    rospy.init_node('imu_euler_angle_publisher')

    rospy.Subscriber("imu_data", Imu, imu_callback)

    rospy.spin()

if __name__ == '__main__':
    main()