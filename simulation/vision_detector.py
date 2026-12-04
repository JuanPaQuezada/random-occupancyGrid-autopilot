import rospy
import numpy as np
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path
import cv2
import random
import math
class VisionDetector:
    def __init__(self):
        rospy.init_node('vision_detector_node', anonymous=True)
        self.img_sub=rospy.Publisher('/camera/image_processed', Image, queue_size=1)
        self.obs_pub=rospy.Publisher('/detected_obstacles', Point, queue_size=10)
        self.fov_pub=rospy.Publisher('/fov_cone', Marker, queue_size=1) 
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.Subscriber('/planned_path', Path, self.path_callback)

        self.robot_pos=(0.0, 0.0)
        self.current_path=[]
        self.last_spawn_time=rospy.Time.now()
        self.active_cone_world=None
        self.obstacle_reported=False
        self.rate=rospy.Rate(10)
    def odom_callback(self, msg):
        self.robot_pos=(msg.pose.pose.position.x - 12.25, msg.pose.pose.position.y-12.25)
    def path_callback(self, msg):
        self.current_path=[(p.pose.position.x, p.pose.position.y) for p in msg.poses]
    def generate_synthetic_frame(self):
        frame=np.full((480, 640, 3), (45, 45, 45), dtype=np.uint8)

        # Draw lines
        cv2.line(frame, (150,480),(260,200),(255,200,0),3)
        cv2.line(frame, (490,480),(380,200),(255,200,0),3)
        if self.active_cone_world is not None:
            cv2.rectangle(frame, (240,240), (350, 320), (0, 120, 255), -1)
            pass
        return frame
    def detect_obstacles(self, frame):
        hsv=cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower=np.array([5, 150, 150])
        upper=np.array([20, 255, 255])
        mask=cv2.inRange(hsv, lower, upper)
        contours, _=cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        # if find any contours with area > 500
        for cnt in contours:
            area=cv2.contourArea(cnt)
            if area>500:
                x,y,w,h=cv2.boundingRect(cnt)
                cv2.rectangle(frame, (x,y), (x+w, y+h), (0, 255, 0), 2)
                cv2.putText(frame, "Obstacle detected", (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                return True, frame
        return False, frame
    def publish_ros_image(self, frame):
        msg=Image()
        msg.header.stamp=rospy.Time.now()
        msg.header.frame_id="camera_link"
        msg.height, msg.width=frame.shape[:2]
        msg.encoding="bgr8"
        msg.is_bigendian=0
        msg.step=frame.shape[1]*3
        msg.data=frame.tobytes()
        self.img_sub.publish(msg)

    def publish_fov_cone(self, is_detecting=False):
        marker = Marker()
        marker.header.frame_id = "base_footprint"  
        marker.header.stamp = rospy.Time.now()
        marker.ns = "camera_fov"
        marker.id = 0
        marker.type = Marker.TRIANGLE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0

        if is_detecting:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.5, 0.0
            marker.color.a = 0.45
        else:
            marker.color.r, marker.color.g, marker.color.b = 0.1, 0.7, 1.0
            marker.color.a = 0.30

        range_dist = 3.5
        fov_angle = math.radians(60)
        segments = 16  
        origin = Point(x=0.05, y=0.0, z=0.03)         
        for i in range(segments):
            a1 = -fov_angle / 2.0 + (fov_angle * i / segments)
            a2 = -fov_angle / 2.0 + (fov_angle * (i + 1) / segments)
            p1 = Point(x=range_dist * math.cos(a1), y=range_dist * math.sin(a1), z=0.03)
            p2 = Point(x=range_dist * math.cos(a2), y=range_dist * math.sin(a2), z=0.03)
            marker.points.extend([origin, p1, p2])
        self.fov_pub.publish(marker)
    def run(self):
        while not rospy.is_shutdown():
            if(rospy.Time.now()-self.last_spawn_time).to_sec()>random.uniform(3,8) and len(self.current_path)>8:
                 closest_point=min(range(len(self.current_path)), key=lambda i: (self.current_path[i][0]-self.robot_pos[0])**2+(self.current_path[i][1]-self.robot_pos[1])**2)
                 target_idx=closest_point + (random.randint(4,7))
                 if target_idx<len(self.current_path)-2:
                    self.active_cone_world=self.current_path[target_idx]
                    self.obstacle_reported=False
                    self.last_spawn_time=rospy.Time.now()
            frame=self.generate_synthetic_frame()
            detected, processed_frame=self.detect_obstacles(frame)
            if detected and self.active_cone_world is not None:
                if not self.obstacle_reported:
                    obs_msg=Point(x=self.active_cone_world[0], y=self.active_cone_world[1], z=0.0)
                    self.obs_pub.publish(obs_msg)
                    self.obstacle_reported=True

                    # keep the obstacle on the frame for 2 seconds
                if (rospy.Time.now()-self.last_spawn_time).to_sec()>=2:
                        self.active_cone_world=None #Avoid publishing the same obstacle multiple time 
                        self.obstacle_reported=False
            self.publish_ros_image(processed_frame)
            self.publish_fov_cone(is_detecting=(self.active_cone_world is not None))
            self.rate.sleep()
if __name__=="__main__":
    try:
        detector=VisionDetector()
        detector.run()
    except rospy.ROSInterruptException:
        pass

