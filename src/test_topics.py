#!/usr/bin/env python



# use the BEP_test_topics.launch file for this test
#
#


import rospy
import time
import os
import numpy as np
import sys
from std_msgs.msg import Float32, Float32MultiArray
from nav_msgs.msg import Odometry

class BEP_test_topics:
    def __init__(self, car_number):
        self.car_number = car_number

        self.last_time_arduino_received = None
        self.current_arduino_arrival_time = None  # Stores the exact arrival of the latest packet
        self.time_differences_arduino = []

        # --- New variables for rosserial transmission latency ---
        self.arduino_clock_offset_ms = None
        self.transmission_latencies = []

        # Odometry time tracking
        self.last_time_odom = None
        self.time_differences_odom = []
        self.odometry_latencies = []

        self.test_samples = 150

        rospy.init_node('BEP_test_topics_' + str(car_number), anonymous=True)
        rospy.Subscriber('/arduino_data_' + str(car_number), Float32MultiArray, self.callback_arduino)
        rospy.Subscriber('/odom_' + str(car_number), Odometry, self.callback_odom)
    
    def callback_arduino(self, msg):
        current_time = rospy.Time.now().to_sec() * 1000 # convert to ms
        self.current_arduino_arrival_time = current_time 

        # Compute time between consecutive messages received on Jetson
        if self.last_time_arduino_received is not None:
            time_diff_received = current_time - self.last_time_arduino_received
            if len(self.time_differences_arduino) < self.test_samples:
                self.time_differences_arduino.append(time_diff_received)

        # --- Transmission Latency Calculation ---
        if len(msg.data) >= 5:
            arduino_micros = msg.data[4]
            arduino_ms = arduino_micros / 1000.0  # convert micros to ms

            # Establish baseline clock offset on the very first sample
            if self.arduino_clock_offset_ms is None:
                # Assumes the first message's transit time is close to 0 to establish reference
                self.arduino_clock_offset_ms = current_time - arduino_ms
            
            # Estimate what time the Jetson clock was when the Arduino sent the message
            estimated_send_time = arduino_ms + self.arduino_clock_offset_ms
            
            # Transmission latency is the current time minus the estimated send time
            transmission_latency = current_time - estimated_send_time
            
            if len(self.transmission_latencies) < self.test_samples:
                self.transmission_latencies.append(transmission_latency)
        
        self.last_time_arduino_received = current_time

        # Check if both datasets have finished collecting samples to print summary
        self.check_and_report()


    def callback_odom(self, msg):
        odom_time = msg.header.stamp.to_sec() * 1000 # convert to ms
        
        if self.last_time_odom is not None:
            time_diff = odom_time - self.last_time_odom
            if len(self.time_differences_odom) < self.test_samples:
                self.time_differences_odom.append(time_diff)
                
                # Match odom time to the specific arrival time of the Arduino data that generated it.
                if self.current_arduino_arrival_time is not None:
                    odometry_latency = odom_time - self.current_arduino_arrival_time
                    self.odometry_latencies.append(odometry_latency)
        
        self.last_time_odom = odom_time
        
        # Check if both datasets have finished collecting samples to print summary
        self.check_and_report()


    
    def check_and_report(self):
        # Only print and exit once both lists have reached the desired test_samples
        if len(self.time_differences_arduino) >= self.test_samples and len(self.time_differences_odom) >= self.test_samples:
            avg_arduino_diff = sum(self.time_differences_arduino) / float(len(self.time_differences_arduino))
            min_arduino_diff = min(self.time_differences_arduino)
            max_arduino_diff = max(self.time_differences_arduino)

            avg_odom_diff = sum(self.time_differences_odom) / float(len(self.time_differences_odom))
            min_odom_diff = min(self.time_differences_odom)
            max_odom_diff = max(self.time_differences_odom)
            # avg_latency = sum(self.odometry_latencies) / float(len(self.odometry_latencies)) if self.odometry_latencies else 0.0

            print("\n--- TEST RESULTS ---")
            print("Avg Arduino message interval: {:.4f} ms".format(avg_arduino_diff))
            print("Max Arduino message interval: {:.4f} ms".format(min_arduino_diff))
            print("Min Arduino message interval: {:.4f} ms".format(max_arduino_diff))
            
            print("Avg Odometry message interval: {:.4f} ms".format(avg_odom_diff))
            print("Min Odometry message interval: {:.4f} ms".format(min_odom_diff))
            print("Max Odometry message interval: {:.4f} ms".format(max_odom_diff))
            # print("Avg Odometry pipeline latency: {:.4f} ms".format(avg_latency))

            # Relative transmission jitter summary
            avg_trans_latency = sum(self.transmission_latencies) / float(len(self.transmission_latencies)) if self.transmission_latencies else 0.0
            min_trans = min(self.transmission_latencies) if self.transmission_latencies else 0.0
            max_trans = max(self.transmission_latencies) if self.transmission_latencies else 0.0

            print("--------------------")
            print("Rosserial Transmission Latency (Relative to packet #1):")
            print("  Avg Delta: {:.4f} ms".format(avg_trans_latency))
            print("  Min Delta: {:.4f} ms".format(min_trans))
            print("  Max Delta: {:.4f} ms".format(max_trans))
            print("  Jitter (Max - Min): {:.4f} ms".format(max_trans - min_trans))
            print("--------------------")
            
            sys.exit(0)  # Safe exit

    def run(self):
        rospy.spin() # keep alive


if __name__ == '__main__':
    try:
        try:
            car_number = os.environ['car_number']
        except KeyError:
            car_number = 1  # default to 1 if env var is not set

        bep_test_obj = BEP_test_topics(car_number)
        bep_test_obj.run()

    except rospy.ROSInterruptException:
        pass