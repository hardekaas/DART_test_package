#!/usr/bin/env python

import rospy
import time
import os
import numpy as np
import tf_conversions
import math
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped


class BEP_test:
    def __init__(self, car_number):
        self.car_number = car_number
        rospy.init_node('BEP_test_' + str(car_number), anonymous=True)

        # Setup topics publishing and nodes
        self.pub_throttle = rospy.Publisher('throttle_' + str(car_number), Float32, queue_size=8)
        self.pub_steering = rospy.Publisher('steering_' + str(car_number), Float32, queue_size=8)
        # also publishing safety value
        self.pub_safety_value = rospy.Publisher('safety_value', Float32, queue_size=8)

        # setup subscriber for the odometry
        rospy.Subscriber('odom_' + str(car_number), Odometry, self.odom_callback)

        # PD-controller
        self.Kp = 2.0
        self.Kd = 0.5
        self.target_yaw = 1.0
        self.max_yaw_rate = 0.5
        self.last_time = 0.0

        # initialize odometry variables
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.w = 0.0

        # initialize vicon
        rospy.Subscriber('/vrpn_client_node/jetracer2/pose', PoseStamped, self.vicon_callback)

        # initialize vicon variables
        self.vicon_x = 0.0
        self.vicon_y = 0.0
        self.vicon_theta = 0.0

        # keeping track of first position
        self.first_vicon_x = 0.0
        self.first_vicon_y = 0.0
        self.first_vicon_theta = 0.0
        self.last_vicon_msg_recieved = float('inf')


    def run_test(self):
        self.pub_safety_value.publish(1)
        print("Safety value sent")


        stop = False
        while not rospy.is_shutdown() and not stop:
            # startup sequence for calibrating steering
            rospy.sleep(0.5)

            self.drive(0.0, -1.0, dur=1.0)
            self.drive(0.0, 1.0, dur=1.0)

            #testing
            # self.drive(0.2, 0.0, dur=2.0)

            # self.drive(0.2, -1.0, dur=1.5)

            self.drive(0.2, 0.0, dur=2.0)

            self.drive(-0.25, 0.0, dur=1.5)

            # self.drive(0.2, 0.0, dur=1.0)

            stop = True

        self.drive(0.0, 0.0, dur=0.5)

        rospy.sleep(2)

        print("\nLast odometry position: \nx:" + str(self.x) + "\ny:" + str(self.y) + "\ntheta:" + str(self.theta))

        print("\nFirst Vicon position: \nx:" + str(self.first_vicon_x) + "\ny:" + str(self.first_vicon_y) + "\ntheta:" + str(self.first_vicon_theta))
        print("\nLast Vicon position: \nx:" + str(self.vicon_x) + "\ny:" + str(self.vicon_y) + "\ntheta:" + str(self.vicon_theta))

        # compute vicon difference
        diff_x = self.vicon_x - self.first_vicon_x
        diff_y = self.vicon_y - self.first_vicon_y
        diff_theta = self.vicon_theta - self.first_vicon_theta

        print("\nVicon relative difference: \nx:" + str(diff_x) + "\ny:" + str(diff_y) + "\ntheta:" + str(diff_theta))

        
        





    def drive(self, throttle, steering, dur):
        throttle = max(-1.0, min(throttle, 1.0))
        steering = max(-1.0, min(steering, 1.0))

        # init time variables
        rate = rospy.Rate(50)
        start_time = rospy.Time.now().to_sec()
        end_time = start_time + dur

        # loop variables
        self.last_time = rospy.Time.now().to_sec()

        while rospy.Time.now().to_sec() < end_time and not rospy.is_shutdown():
            current_time = rospy.Time.now().to_sec()
            dt = current_time - self.last_time
            self.last_time = current_time

            # default to 50hz in case dt doesn't update correctly
            if dt <= 0:
                dt = 0.02

            if abs(throttle) > 0.0 and abs(steering) < 0.05: # only apply PD-controller if vehicle actually drives
                yaw_rate = steering * self.max_yaw_rate 
                self.target_yaw = yaw_rate * dt
                self.target_yaw = (yaw_rate + math.pi) % (2 * math.pi) - math.pi

                yaw_error = self.target_yaw - self.theta
                yaw_error = (yaw_error + math.pi) % (2 * math.pi) - math.pi

                p_term = self.Kp * yaw_error
                d_term = -self.Kd * self.w
                steering_corr = p_term + d_term
            else: 
                steering_corr = steering
            
            steering_corr = max(-1.0, min(steering_corr, 1.0))

            
            print("Publishing steering: " + str(steering_corr))
            self.pub_steering.publish(steering_corr)

            self.pub_safety_value.publish(1)

            # print("Publishing throttle: " + str(throttle))
            self.pub_throttle.publish(throttle)



    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = np.array([msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w])
        self.zyx_euler_angles = tf_conversions.transformations.euler_from_quaternion(q, 'rzyx')
        theta = self.zyx_euler_angles[0]
        
        w = msg.twist.twist.angular.z

        self.x, self.y, self.theta, self.w = x, y, theta, w


    def vicon_callback(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        q = np.array([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
        self.zyx_euler_angles = tf_conversions.transformations.euler_from_quaternion(q, 'rzyx')
        theta = self.zyx_euler_angles[0]

        time_now = msg.header.stamp.to_sec()

        if time_now < self.last_vicon_msg_recieved:
            self.first_vicon_x = x
            self.first_vicon_y = y
            self.first_vicon_theta = theta
            
            self.last_vicon_msg_recieved = time_now
        
        self.vicon_x = x 
        self.vicon_y = y
        self.vicon_theta = theta
        self.vicon_state = [x, y, theta]



if __name__ == '__main__':
    try:
        try:
            car_number = os.environ['car_number']
        except KeyError:
            car_number = 1  # default to 1 if env var is not set

        bep_test_obj = BEP_test(car_number)
        bep_test_obj.run_test()


    except rospy.ROSInterruptException:
        pass