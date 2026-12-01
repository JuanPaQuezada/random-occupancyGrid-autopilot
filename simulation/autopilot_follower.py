import rospy
import math
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion

class AutopilotFollower:
    def __init__(self):
        rospy.init_node('autopilot_follower_node', anonymous=True)
        self.cmd_pub=rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        rospy.Subscriber('/planned_path', Path, self.path_callback)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        
        #parameters
        self.waypoints=[]
        self.current_idx=0
        self.robot_x=0.0
        self.robot_y=0.0
        self.robot_yaw=0.0
        self.odom_received=False
        self.rate=rospy.Rate(20)
       
    def path_callback(self, msg):
        #save the x,y points in general coordinates 'map'
        self.waypoints=[(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.current_idx=0
        rospy.loginfo(f"Autopilot: Received new path with {self.waypoints} waypoints.")

    def odom_callback(self, msg):
        #convert odometry to general coordinates 'map'
        self.robot_x=msg.pose.pose.position.x-12.25
        self.robot_y=msg.pose.pose.position.y-12.25
        orientation_q=msg.pose.pose.orientation
        _, _, self.robot_yaw=euler_from_quaternion([orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])
        self.odom_received=True
    
    def run(self):
        rospy.loginfo("Autopilot: Starting autopilot follower node.")
        while not rospy.is_shutdown():
            if not self.waypoints or not self.odom_received:
                self.rate.sleep()
                continue

            if self.current_idx>=len(self.waypoints):
                self.cmd_pub.publish(Twist()) # stop the robot
                rospy.loginfo_once("Mission complete: Reached the end of the path")
                self.rate.sleep()
                continue

            target_x, target_y=self.waypoints[self.current_idx]
            dx=target_x-self.robot_x
            dy=target_y-self.robot_y
            distance=math.sqrt(dx**2+dy**2)

            #if the robot is near the target waypoint, move to the next one
            if distance<0.25:
                self.current_idx+=1
                continue

            #Proportional controller for linear and angular velocity
            target_angle=math.atan2(dy, dx)
            angle_diff=math.atan2(math.sin(target_angle-self.robot_yaw), math.cos(target_angle-self.robot_yaw))
            cmd=Twist()
            angular_vel=max(-3.5, min(3.5, 3.0*angle_diff))  # limit angular velocity
            #if the turn angle is very close, spin in place to correct the orientation
            if abs(angle_diff)>0.4:
                cmd.linear.x=0.00
                cmd.angular.z=angular_vel
            else:
                cmd.linear.x=min(0.85, 1.5*distance+0.30)
                cmd.angular.z=angular_vel
            self.cmd_pub.publish(cmd)
            self.rate.sleep()

if __name__=="__main__":
    try:
        follower=AutopilotFollower()
        follower.run()
    except rospy.ROSInterruptException:
        pass

