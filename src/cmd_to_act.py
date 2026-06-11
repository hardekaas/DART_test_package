#!/usr/bin/env python

# use the regular BEP_test.launch file for this test
#
#

import rospy
import time
import os
import numpy as np
import sys
from std_msgs.msg import Float32, Float32MultiArray
from nav_msgs.msg import Odometry

class BEP_test_cmd_to_act:
    def __init__(self, car_number):
        self.car_number = car_number

        rospy.init_node('latency_measurer_node', anonymous=True)

        # Test snelheid
        self.test_speed = 0.3  # throttle waarde tussen -1 en 1
        self.test_iterations = 10

        # Variabelen om de tijd bij te houden
        self.cmd_sent_time = None
        self.waiting_for_echo = False

        self.latency_measurements = []

        # We subscriben ook op de throttle topic zodat we exact weten WANNEER het commando is verstuurd
        self.throttle_sub = rospy.Subscriber('throttle_' + str(car_number), Float32, self.throttle_callback)
        self.encoder_sub = rospy.Subscriber('arduino_data_' + str(car_number), Float32MultiArray, self.arduino_callback)

        # We publishen data naar de throttle topic
        self.throttle_pub = rospy.Publisher('throttle_' + str(car_number), Float32, queue_size=8)
        
        self.pub_safety_value = rospy.Publisher('safety_value', Float32, queue_size=8)


        rospy.loginfo("Latency Measurer Node is gestart. Wachten op berichten...")

    def throttle_callback(self, msg):
        """Wordt aangeroepen zodra er een commando naar de throttle wordt gestuurd."""
        print(msg.data)
        if not self.waiting_for_echo and float(msg.data) > 0:
            print("Setting waiting for echo true")
            print("Throttle detected: ", msg.data)
            self.cmd_sent_time = rospy.Time.now()
            self.waiting_for_echo = True
            rospy.logdebug("Throttle commando gedetecteerd. Timer gestart.")

    def arduino_callback(self, msg):
        """Wordt aangeroepen zodra er encoder data binnenkomt."""
        vx = msg.data[3]
        if self.waiting_for_echo and self.cmd_sent_time is not None and vx > 0: #vx > 0
            print("Speed detected: ", vx)
            arrival_time = rospy.Time.now()
            
            # Bereken het verschil in seconden
            latency = (arrival_time - self.cmd_sent_time).to_sec()
            
            # Converteer naar milliseconden voor betere leesbaarheid
            latency_ms = latency * 1000.0
            
            self.latency_measurements.append(latency_ms)
            rospy.loginfo(u"Latency gedetecteerd: {:.2f} ms".format(latency_ms))
            
            # Reset de vlag zodat we klaar zijn voor de volgende meting
            print("Setting waiting for echo false")
            self.waiting_for_echo = False

    def run(self):
        # Houdt de node actief
        rospy.sleep(1)  # Wacht even voordat we beginnen met publiceren

        for i in range(self.test_iterations):  # Stuur het aantal commando's dat is opgegeven
            self.pub_safety_value.publish(1)
            self.throttle_pub.publish(self.test_speed)
            rospy.sleep(0.5)
            self.throttle_pub.publish(0.0)
            rospy.sleep(4.0)

        print("Latency resultaten:", self.latency_measurements)
        print("Gemiddelde latency over {} metingen: {:.2f} ms".format(len(self.latency_measurements), np.mean(self.latency_measurements)))



if __name__ == '__main__':
    try:
        try:
            car_number = os.environ['car_number']
        except KeyError:
            car_number = 1  # default to 1 if env var is not set

        bep_test_obj = BEP_test_cmd_to_act(car_number)
        bep_test_obj.run()

    except rospy.ROSInterruptException:
        pass