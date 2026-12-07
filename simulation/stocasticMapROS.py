import os
import sys


ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)
import rospy
from std_msgs.msg import String
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from visualization_msgs.msg import Marker, MarkerArray
from src.mazeMapping import Map 
from src.pathfinding_engine import a_star, visualize_path
import tf2_ros
from src.d_star_lite import DStarLite
from src.connectivity_analyzer import ConnectivityAnalyzer

class StochasticMapROS:
    def __init__(self):
        rospy.init_node('stochastic_map_node', anonymous=True)
        self.map_pub = rospy.Publisher('/stochastic_map', OccupancyGrid, queue_size=10, latch=True)
        self.wall_pub = rospy.Publisher('/maze_walls_3d', Marker, queue_size=10,latch=True)
        self.dyn_obs_pub = rospy.Publisher('/dynamic_obstacles_3d', MarkerArray, queue_size=10, latch=True)
        self.isolated_pub = rospy.Publisher('/isolated_zones_3d', Marker, queue_size=10, latch=True)
        self.dyn_cars_array=MarkerArray()
        self.car_id_counter=0
        self.path_pub=rospy.Publisher('/planned_path', Path, queue_size=10, latch=True) 
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.Subscriber('/detected_obstacles', Point, self.obstacle_callback)
        self.resolution=0.5
        self.wall_height=1.0
        self.width=50
        self.height=50
        self.robot_grid_pos=(0,0)
        self.dstar=None
        self.grid=None
        self.tf_broadcaster=tf2_ros.StaticTransformBroadcaster()
        static_tf=TransformStamped()
        static_tf.header.stamp=rospy.Time.now()
        static_tf.header.frame_id="map"
        static_tf.child_frame_id="odom"
        static_tf.transform.translation.x=-12.25
        static_tf.transform.translation.y=-12.25
        static_tf.transform.translation.z=0.0
        static_tf.transform.rotation.w=1.0
        self.tf_broadcaster.sendTransform(static_tf)

    def odom_callback(self, msg):
        world_x=msg.pose.pose.position.x-12.25
        world_y=msg.pose.pose.position.y-12.25
        gx=max(0, min(self.width-1, int((world_x+12.5)/self.resolution)))
        gy=max(0, min(self.height-1, int((world_y+12.5)/self.resolution)))
        self.robot_grid_pos=(gx,gy)
    def generate_and_publish_map(self,ambient_density):
        start_node = (0, 0)
        goal_node = (49, 49)
        resolution = 0.5
        wall_height = 1.0
        width = 50
        height = 50
        map_instance = Map(width=50, height=50, density_rate=ambient_density, hardness_rate=0.5, start=start_node, goal=goal_node, seed=42)
        self.grid = map_instance.generate_map()
        grid=self.grid

        # Publish the generated map as a PoseStamped message
        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = rospy.Time.now()
        grid_msg.header.frame_id = "map"
        grid_msg.info.width = 50
        grid_msg.info.height = 50

        # marker 3D for obstacles
        self.dyn_marker=Marker()
        self.dyn_marker.header.frame_id="map"
        self.dyn_marker.ns="dynamic_obstacles"
        self.dyn_marker.id=1
        self.dyn_marker.type=Marker.CUBE_LIST
        self.dyn_marker.action=Marker.ADD
        self.dyn_marker.pose.orientation.w=1.0
        self.dyn_marker.scale.x=self.resolution
        self.dyn_marker.scale.y=self.resolution
        self.dyn_marker.scale.z=self.wall_height
        self.dyn_marker.color.r=0.95
        self.dyn_marker.color.g=0.15
        self.dyn_marker.color.b=0.15
        self.dyn_marker.color.a=0.95

        #position
        grid_msg.info.origin.position.x = -12.5
        grid_msg.info.origin.position.y = -12.5
        grid_msg.info.origin.position.z = 0.0
        grid_msg.info.origin.orientation.x = 0.0 #without rotation
        grid_msg.info.resolution = 0.5
        grid_msg.info.origin.orientation.w = 1.0

        # 3D 
        marker=Marker()
        marker.header.frame_id="map"
        marker.header.stamp=rospy.Time.now()
        marker.ns="stochastic_map"
        marker.id=0
        marker.type=Marker.CUBE_LIST
        marker.action=Marker.ADD
        marker.pose.orientation.w=1.0

        #size of the cube
        marker.scale.x=resolution
        marker.scale.y=resolution
        marker.scale.z=wall_height

        #color of the cube
        marker.color.r=0.2
        marker.color.g=0.6
        marker.color.b=0.9
        marker.color.a=0.9
        flat_data=[]
        for y in range(width):
            for x in range(height):
                cell=grid[y][x]
                if cell==float('inf'):
                    flat_data.append(100)  # Occupied
                    p=Point()
                    p.x=-12.5+(x+0.5)*resolution
                    p.y=-12.5+(y+0.5)*resolution
                    p.z=wall_height/2.0 
                    marker.points.append(p)
                else:
                    flat_data.append(0)  # Free
        grid_msg.data=flat_data
        #publish the map
        self.map_pub.publish(grid_msg)
        self.wall_pub.publish(marker)

        self.dstar=DStarLite(grid=grid, start=start_node, goal=goal_node)
        initial_route=self.dstar.get_path()
        self.publish_path(initial_route, resolution)
        self.update_connectivity_zones()
    def obstacle_callback(self, msg):
        if self.dstar is None:
            return
        obs_x=max(0, min(self.width-1, int((msg.x+12.5)/self.resolution)))
        obs_y=max(0, min(self.height-1, int((msg.y+12.5)/self.resolution)))

        # ignore if the obstacle is a wall or goal
        if self.grid[obs_y][obs_x]==float('inf') or (obs_x, obs_y)==self.dstar.goal or (obs_x, obs_y)==self.robot_grid_pos:
            return
        rospy.logwarn(f"Dynamic obstacle detected at grid position: ({obs_x},{obs_y})")

        prev_cost=self.grid[obs_y][obs_x]
        self.dstar.update_obstacle((obs_x, obs_y), self.robot_grid_pos)
        new_route=self.dstar.get_path()
        if not new_route:
            rospy.logwarn("No path found after adding the dynamic obstacle. Reverting the change.")
            self.dstar.update_obstacle((obs_x, obs_y), self.robot_grid_pos, prev_cost)  # Revert the change
            return
        # Draw the new red object in 3D
        p=Point(x=-12.5+(obs_x+0.5)*self.resolution, y=-12.5+(obs_y+0.5)*self.resolution, z=self.wall_height/2.0)
        self.dyn_marker.header.stamp=rospy.Time.now()
       
        wx = -12.5 + (obs_x + 0.5) * self.resolution
        wy = -12.5 + (obs_y + 0.5) * self.resolution
        self.add_3d_car_obstacle(wx, wy)
        # Replan the path incrementally since the robot's position
        self.publish_path(new_route, self.resolution)
        self.update_connectivity_zones()

    def update_connectivity_zones(self):
        # Define tus 3 hospitales en zonas transitables de la ciudad
        hospitals = [(0, 0), (25, 25), (49, 49)]
        analyzer = ConnectivityAnalyzer(self.grid)
        components = analyzer.find_connected_components()
        isolated = analyzer.find_isolated_zones(hospitals)

        rospy.loginfo(f"Conectividad: {len(components)} componentes conexas | {len(isolated)} celdas aisladas.")

        iso_marker = Marker()
        iso_marker.header.frame_id = "map"
        iso_marker.header.stamp = rospy.Time.now()
        iso_marker.ns = "isolated_zones"
        iso_marker.id = 2
        iso_marker.type = Marker.CUBE_LIST
        iso_marker.action = Marker.ADD
        iso_marker.pose.orientation.w = 1.0
        iso_marker.scale.x = self.resolution
        iso_marker.scale.y = self.resolution
        iso_marker.scale.z = 0.04  # Alfombra sobre el pavimento

        # Color morado/magenta translúcido para zonas sin acceso a hospitales
        iso_marker.color.r = 0.75
        iso_marker.color.g = 0.10
        iso_marker.color.b = 0.85
        iso_marker.color.a = 0.70

        for (x, y) in isolated:
            p = Point(
                x=-12.5 + (x + 0.5) * self.resolution,
                y=-12.5 + (y + 0.5) * self.resolution,
                z=0.02
            )
            iso_marker.points.append(p)

        self.isolated_pub.publish(iso_marker)
    def add_3d_car_obstacle(self, wx, wy):
        car = Marker()
        car.header.frame_id = "map"
        car.header.stamp = rospy.Time.now()
        car.ns = "tesla_obstacles"
        car.id = self.car_id_counter
        car.type = Marker.MESH_RESOURCE
        car.mesh_resource = "file:///workspace/simulation/roadster.stl"
        car.action = Marker.ADD

        car.pose.position.x = wx
        car.pose.position.y = wy
        car.pose.position.z = 0.0
        car.pose.orientation.w = 1.0

        car.scale.x = 0.003
        car.scale.y = 0.003
        car.scale.z = 0.003

        # Color rojo Tesla
        car.color.r = 0.90
        car.color.g = 0.10
        car.color.b = 0.10
        car.color.a = 1.0

        self.dyn_cars_array.markers.append(car)
        self.car_id_counter += 1
        self.dyn_obs_pub.publish(self.dyn_cars_array)
    def path_finding(self, grid, start, goal):
        route = a_star(grid, start, goal)
        show_route = visualize_path(cost_map=grid, path=route, start=start, goal=goal)
        return route, show_route
    def publish_path(self, route, resolution):
        if not route:
            rospy.logwarn("No path found from start to goal.")
            return
        path_msg=Path()
        path_msg.header.stamp=rospy.Time.now()
        path_msg.header.frame_id="map"
        for (x,y) in route:
            pose=PoseStamped()
            pose.header.stamp=rospy.Time.now()
            pose.header.frame_id="map"
            pose.pose.position.x=-12.5+(x+0.5)*resolution
            pose.pose.position.y=-12.5+(y+0.5)*resolution
            pose.pose.position.z=0.05
            pose.pose.orientation.w=1.0
            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)
        rospy.loginfo("Path published with {} waypoints.".format(len(route)))


    
    
if __name__ == '__main__':
    try:
        ros_node = StochasticMapROS()
        rospy.sleep(0.5)  # Wait for the publishers to initialize
        ambient_density = 0.3
        ros_node.generate_and_publish_map(ambient_density)
        rospy.spin()  # Keep the node running
    except rospy.ROSInterruptException:
        pass

