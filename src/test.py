import rospy

from std_msgs.msg import Float32

pub_throttle = rospy.Publisher('throttle_5', Float32, queue_size=8)

stop = False
while not rospy.is_shutdown() and not stop
    rospy.sleep(0.5)

    pub_throttle.publish(0.2)

    rospy.sleep(0.5)

    pub_throttle.publish(-0.2)

    rospy.sleep(1)

    pub_throttle.publish(0.0)

    stop = True