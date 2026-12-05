#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import tf.transformations as tft


class ParkingPlatformMaster:

    def __init__(self, slot):

        rospy.init_node("parking_master_node")

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        rospy.Subscriber("/odom", Odometry, self.odom_cb)

        self.slot = slot

        # slot center coordinate
        self.slot_x = 2 + (slot-1)*4

        # parking depth
        self.park_y = 6.8

        self.state = "GO_TO_SLOT"

        self.x = 0
        self.y = 0
        self.yaw = 0

        self.home_x = 0
        self.home_saved = False


    def normalize(self,a):
        return math.atan2(math.sin(a), math.cos(a))


    def odom_cb(self,msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        _,_,self.yaw = tft.euler_from_quaternion([q.x,q.y,q.z,q.w])

        if not self.home_saved:
            self.home_x = self.x
            self.home_saved = True


    def run(self):

        rate = rospy.Rate(10)
        rospy.sleep(2)

        while not rospy.is_shutdown():

            twist = Twist()

            # DRIVE TO SLOT X POSITION
            if self.state == "GO_TO_SLOT":

                twist.linear.x = 0.8
                twist.angular.z = -0.6*self.yaw

                if self.x >= self.slot_x:

                    rospy.loginfo("Slot reached")

                    self.state = "TURN"


            # TURN INTO SLOT
            elif self.state == "TURN":

                target = math.pi/2
                err = self.normalize(target - self.yaw)

                if abs(err) < 0.05:

                    rospy.loginfo("Aligned with slot")
                    self.cmd_pub.publish(Twist())
                    rospy.sleep(0.5)

                    self.state = "PARK"

                else:

                    twist.angular.z = 0.4*err


            # PARK
            elif self.state == "PARK":

                twist.linear.x = 0.25

                if self.y >= self.park_y:

                    rospy.loginfo("Parked correctly")

                    self.cmd_pub.publish(Twist())
                    rospy.sleep(1)

                    self.state = "REVERSE"


            # REVERSE OUT
            elif self.state == "REVERSE":

                twist.linear.x = -0.6

                if self.y <= 0.5:

                    self.state = "TURN_HOME"


            # TURN BACK
            elif self.state == "TURN_HOME":

                err = self.normalize(0 - self.yaw)

                if abs(err) < 0.05:

                    self.state = "GO_HOME"

                else:

                    twist.angular.z = 0.4*err


            # RETURN HOME
            elif self.state == "GO_HOME":

                twist.linear.x = -0.8

                if self.x <= self.home_x+0.2:

                    rospy.loginfo("Mission Complete")

                    self.state = "STOP"


            elif self.state == "STOP":

                self.cmd_pub.publish(Twist())
                break


            self.cmd_pub.publish(twist)
            rate.sleep()


if __name__ == "__main__":

    try:

        slot = int(input("Enter Slot (1-6): "))

        ParkingPlatformMaster(slot).run()

    except rospy.ROSInterruptException:
        pass
