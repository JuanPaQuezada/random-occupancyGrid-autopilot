# Random Occupancy Grid Autopilot
An autonomous maze-solving system featuring probabilistic occupancy grids, stochastic terrain generation, and real-time pathfinding with D* Lite replanning in ROS, RViz, and Gazebo.

<p align="center">
    <img width="1110" height="756" alt="image" src="https://github.com/user-attachments/assets/3b712f5c-e937-4b2b-aab8-131d150bbd6f" />
</p>

## Adaptive Path Clearance and Wall Avoidance

The pathfinding engine validates the neighboring quadrants around each candidate cell through the `has_clearance` function. This validation checks whether an obstacle is present within the configured clearance distance, allowing the A* algorithm to redirect the route before it reaches a wall or another blocked object.

The navigation cost includes a preference for paths that preserve one free cell between the route and nearby obstacles. When a candidate cell satisfies `clearance=1`, it keeps the preferred safety margin. If no route with this separation is available, the algorithm falls back to `clearance=0`, allowing it to pass through a narrow opening while still rejecting cells that are actual obstacles.

A penalty is added to candidates without the preferred clearance. This penalty does not make narrow passages impossible; it only makes them less attractive than equivalent paths that maintain one cell of separation. As a result, the planner avoids walls whenever possible while preserving the ability to find a valid path through constrained areas.
<p align="center">
    <img width="1207" height="847" alt="image" src="https://github.com/user-attachments/assets/a85d9833-007a-4713-af70-09ceb90fd4a5" />
</p>
## Spatial Generation and Computational Cost Reduction

The `Map` class implements the representation and generation of the navigation environment through a stochastic occupancy grid. Instead of determining the state of each cell using a sequential random process, the system uses spatial hashing to calculate each cell's value independently based on its position and a seed.

This procedure generates values that appear random while remaining reproducible and consistent for the same position and seed. The primary advantage is that a cell's state can be obtained on demand without storing the entire map or iterating through all previous cells, reducing memory usage and computational overhead.
<p align="center">
    <img width="248" height="219" alt="image" src="https://github.com/user-attachments/assets/a5658819-cf5e-42a9-bb12-2c7fefc8dbbf" />
</p>

The `get_cell_cost` function adds an important exception to the probabilistic model: positions belonging to `carved_corridors` always receive a cost of `1.0`, even if the hash would otherwise classify them as obstacles or high-cost terrain. This guarantees that the generated maze contains traversable routes for the navigation algorithms.

From a scientific perspective, the design separates two processes with different purposes: *spatial hashing* deterministically controls the distribution of obstacles, while the path-carving process guarantees connectivity and solvability. This combination provides both stochastic variability and reproducible experiments.
<p align="center">
    <img width="1030" height="959" alt="image" src="https://github.com/user-attachments/assets/fc97a803-733a-498f-b10b-a83800ac1200" />
</p>

```mermaid
flowchart TD
    %% Node styles
    classDef startEnd fill:#F1C40F,stroke:#D68910,stroke-width:2px,color:#000;
    classDef process fill:#3498DB,stroke:#2980B9,stroke-width:2px,color:#fff;
    classDef condition fill:#E67E22,stroke:#D35400,stroke-width:2px,color:#fff;
    classDef sub fill:#9B59B6,stroke:#8E44AD,stroke-width:2px,color:#fff;

    %% Main flow
    START([Game start]):::startEnd
    M1_INIT["Module 1: Initialize an N × M grid"]:::process

    START --> M1_INIT
    M1_INIT --> M1_NOISE["Calculate continuous Perlin / Gaussian noise"]:::process
    M1_NOISE --> M1_CELL{"Is noise > threshold?"}:::condition
python3 -c "import trimesh; m = trimesh.load('simulation/roadster.stl', force='mesh'); m.apply_translation([-m.centroid[0], -m.centroid[1], -m.bounds[0][2]]); m.export('simulation/roadster.stl')"

    M1_CELL -->|Yes| M1_WALL["Assign impassable obstacle<br/>Cost = ∞"]:::process
    M1_CELL -->|No| M1_COST["Assign continuous terrain<br/>Cost ≥ 1"]:::process

    M1_WALL --> M1_WAVE["Run the Wavefront validator from the goal"]:::sub
    M1_COST --> M1_WAVE

    M1_WAVE --> M1_VALID{"Is there an open and solvable path?"}:::condition
    M1_VALID -->|False| M1_INIT
    M1_VALID -->|True| M3_MODE["Module 3: Select game mode"]:::process

    %% Game modes
    M3_MODE --> M3_CHOICE{"Which mode?"}:::condition

    M3_CHOICE -->|MvM| M2_MVM["Autonomous competition:<br/>A* with Manhattan vs. D* / Wavefront"]:::process
    M3_CHOICE -->|HvM| M2_HVM["Human vs. CPU in real time"]:::process
    M3_CHOICE -->|HvH| M2_HVH["Local manual multiplayer"]:::process

    %% Navigation engine
    M2_MVM --> M2_ASTAR
    M2_HVM --> M2_ASTAR
    M2_ASTAR["Module 2: A* engine<br/>Evaluates f(n) = g(n) + h(n)"]:::sub

    M2_ASTAR --> M2_LOOP{"Is the OPEN list empty?"}:::condition
    M2_LOOP -->|Yes| M4_ERR["Module 4: Report route error"]:::process
    M2_LOOP -->|No| M2_POP["Extract the node with the lowest f(n)"]:::process

    M2_POP --> M2_META{"Is the current node the goal?"}:::condition
    M2_META -->|Yes| M4_METRICS["Module 4: Trace the path and display metrics<br/>(ms, nodes)"]:::process
    M2_META -->|No| M2_EXPAND["Expand orthogonal neighbors<br/>and add traversal costs c"]:::process

    M2_EXPAND --> M2_DYN{"Does a stochastic event occur<br/>or does the map change?"}:::condition
    M2_DYN -->|Yes| M2_DSTAR["Reverse replanning with D*"]:::sub
    M2_DYN -->|No| M2_LOOP

    M2_DSTAR --> M2_LOOP

    %% Completion
    M4_ERR --> END([End of game]):::startEnd
    M2_HVH --> M4_METRICS
    M4_METRICS --> END
```

To generate the pseudorandom maze dynamically, the `generate_map` method uses Python's `time` library to create a seed from `time.thread_time_ns()`. This value is assigned to `self.seed`, allowing each maze generation to use a different time-based seed while preserving deterministic spatial hashing and corridor generation for that specific maze.

## ROS Simulation as a Computational Graph

The simulation can be understood as one larger system composed of ROS nodes. In this abstraction, each node is a vertex that performs a focused task, and each topic is a directed, typed edge that carries messages from a publisher to one or more subscribers. Connecting nodes means matching the publisher's topic name and message type with the corresponding subscriber; it does not require a separate graph-matching algorithm.

The current map node, `stochastic_map_node`, generates a 50 × 50 occupancy grid at 0.5 m resolution. It initializes D* Lite on that grid and publishes the resulting map, 3D wall markers, and planned route. The `vision_detector_node` reports newly detected dynamic obstacles, which the map node adds to the grid before incrementally replanning from the robot's current position. RViz subscribes to the map, markers, and route and renders them alongside the robot model. The static transform broadcaster also publishes the `map` to `odom` frame relationship used to align visualization data.

| Topic | Message type | Role in the simulation |
| --- | --- | --- |
| `/stochastic_map` | `nav_msgs/OccupancyGrid` | Two-dimensional occupancy grid; occupied cells are encoded as 100 and free cells as 0. |
| `/maze_walls_3d` | `visualization_msgs/Marker` | `CUBE_LIST` marker containing the 3D positions of occupied cells. |
| `/dynamic_obstacles_3d` | `visualization_msgs/Marker` | `CUBE_LIST` marker containing the positions of detected dynamic obstacles. |
| `/planned_path` | `nav_msgs/Path` | Initial or replanned D* Lite route represented as ordered `PoseStamped` waypoints in the `map` frame. |
| `/detected_obstacles` | `geometry_msgs/Point` | World coordinates of a newly detected simulated obstacle, sent from the vision detector to the map node. |
| `/camera/image_processed` | `sensor_msgs/Image` | Synthetic camera frame annotated by the vision detector after image processing. |
| `/tf_static` | `tf2_msgs/TFMessage` | Carries the static transform relating the `map` and `odom` frames. |

The map, marker, and path publishers are latched. A subscriber that connects after the map node has published can therefore receive the most recently published message, which is useful when RViz starts or reconnects after generation. In `simulation/maze_sim.rviz`, the Map, Marker, and Path displays subscribe to the corresponding topics above.

## Launch, Package, and Build Process

The Docker image provides the ROS Noetic environment and its TurtleBot3 dependencies. During the image build, `dockerfile` installs the required ROS packages, clones the `turtlebot3_simulations` source into `/root/catkin_ws/src`, and runs `catkin_make` after sourcing `/opt/ros/noetic/setup.bash`. The workspace's `devel/setup.bash` is then sourced at runtime so ROS can resolve the compiled simulation packages.

Build and start the environment from the repository root with:

```bash
docker build -t stochastic-maze-autopilot:noetic .
./run_sim.sh
```

`run_sim.sh` builds the image if it is not already available, mounts the repository at `/workspace`, passes through the display environment for RViz, sources the ROS and Catkin environments, and invokes `roslaunch /workspace/simulation/simulation.launch`.

The launch file coordinates the robot description (generated with `xacro`), the TurtleBot3 fake node, `robot_state_publisher`, the stochastic map script, and RViz with the saved configuration. Its `model` argument defaults to `burger`, and `sim_dir` identifies the directory containing the simulation scripts and RViz configuration. The map script is started through a `launch-prefix` that executes `python3` on `stocasticMapROS.py`; the node then publishes its outputs independently over the ROS topics described above.

This repository currently does not define a project-specific Catkin package: there is no project `package.xml` or `CMakeLists.txt`. The launch entries use the installed `turtlebot3_fake` package as their `pkg` value, while the Python map node is invoked from the mounted source directory. The Catkin workspace built in the Docker image belongs to the TurtleBot3 simulation dependency, not to this repository. A dedicated package would be needed before this project could be referenced as its own ROS package in a launch file.

The `simulation.launch` file starts both `autopilot_follower.py` and `vision_detector.py` alongside the map node. The image-processing and replanning flow described below is implemented by the latter two scripts and their ROS topic connections.

## Graph Algorithms and Related Methods Used in the Project

The graph methods in the implementation serve three purposes: connecting sampled maze landmarks into traversable corridors, finding a route through the occupancy grid, and incrementally replanning when a dynamic obstacle is detected. The ROS computation graph is the communication architecture for running these components; it is not itself an additional pathfinding algorithm.

| Algorithm or method | Where it is used | Purpose and implementation status |
| --- | --- | --- |
| Kruskal's algorithm | `src/mazeMapping.py`, `Map.kruskal` | Builds a minimum spanning tree over sampled landmarks using Manhattan-weighted candidate edges. An edge is carved only when it joins different components. |
| Union-Find (disjoint-set) | `src/mazeMapping.py`, inside `Map.kruskal` | Tracks which landmarks are already connected while Kruskal processes edges. `find` uses path compression; accepted edges merge components. The accepted landmark edges are converted to horizontal and vertical carved corridors. |
| A* search | `src/pathfinding_engine.py`, `a_star`; wrapped by `StochasticMapROS.path_finding` | Provides a route-search helper using four-directional neighbors, Manhattan distance, terrain traversal cost, and a wall-proximity penalty from the Brushfire distance map. It is not used by the current ROS initialization and dynamic-replanning flow, which uses D* Lite. `has_clearance` still rejects obstacle cells and identifies when the preferred one-cell clearance is unavailable; in that case, the safety penalty is at least 0.5. |
| D* Lite | `src/d_star_lite.py`, `DStarLite`; used by `simulation/stocasticMapROS.py` | Computes the initial route and updates it when a detected obstacle changes a cell's traversability. It uses four-directional neighbors, Manhattan distance, and the `g`/`rhs` values and priority queue to repair the route incrementally from the robot's current grid position. In this implementation, traversable cells have unit cost and occupied cells are impassable. |
| Brushfire / multi-source BFS distance transform | `src/pathfinding_engine.py`, `bushfire_distance_bfs`; called by `a_star` | Seeds the BFS queue with every obstacle cell at distance 0, then propagates through free cells in four directions. The resulting map gives each reachable free cell its grid distance to the nearest wall. A* uses it to penalize paths near walls and favor cells farther into a corridor; it complements `has_clearance` rather than replacing it. |
| Spatial hashing | `src/mazeMapping.py`, `space_hashing` | Assigns obstacle or free-cell costs from coordinates and a seed. This produces the stochastic occupancy grid; it is a deterministic spatial sampling method for a given seed, not a graph-search algorithm. |
| HSV color segmentation and contour detection | `simulation/vision_detector.py`, `VisionDetector.detect_obstacles` | Uses OpenCV to threshold orange regions in the generated image and find contours larger than 500 pixels. This is a computer-vision method, not a graph-search algorithm; a detection is reported to ROS so D* Lite can replan around the corresponding simulated obstacle. |

The Brushfire distance transform is a multi-source BFS used to compute wall clearance; it is not a Wavefront path-planning search. The repository also does not currently implement an algorithmic graph-matching method. The HSV and contour-based detector is listed as a related method because it supplies the dynamic obstacle updates, but it does not search a graph. These methods are distinct from ROS topic connections, which associate publishers and subscribers by topic name and message type.

## Dynamic Obstacle Detection and D* Lite Replanning

The simulation now demonstrates how the robot can react to an obstacle appearing while it follows a planned route. `simulation/vision_detector.py` subscribes to the robot's odometry and the current `/planned_path`. When the path is long enough, it periodically chooses a point several waypoints ahead of the robot and represents a simulated orange cone in a generated image frame. This is a synthetic vision demonstration; it does not read images from a physical camera.

NumPy creates the BGR image as a `uint8` array and builds the lower and upper HSV color bounds used by the detector. OpenCV converts the frame from BGR to HSV, creates a mask for the orange color range, extracts contours, and treats a contour larger than 500 pixels as an obstacle. It annotates detected objects and publishes the processed image on `/camera/image_processed`. Once per simulated object, it publishes the object's corresponding path coordinates as a `geometry_msgs/Point` on `/detected_obstacles`.
<p align="center">
    <img width="250" height="248" alt="image" src="https://github.com/user-attachments/assets/7a28fa6e-fcf9-4d28-96a8-5099536c0ccb" />

</p>
The map node subscribes to `/detected_obstacles`, converts the reported position into grid coordinates, and passes the new obstacle and the robot's current cell to `DStarLite.update_obstacle`. D* Lite updates the affected cells and repairs the route from the robot's current position instead of starting a fresh search over the whole grid. If the update leaves no valid route, the node restores the previous cell cost and keeps the existing route; otherwise, it publishes the revised waypoints on `/planned_path` and displays the dynamic obstacle in RViz.

<p align="center">
  <a href="https://opencv.org/"><img src="https://cdn.jsdelivr.net/gh/devicons/devicon@latest/icons/opencv/opencv-original.svg" width="44" alt="OpenCV logo"></a>
  &nbsp;&nbsp;
  <a href="https://numpy.org/"><img src="https://cdn.jsdelivr.net/gh/devicons/devicon@latest/icons/numpy/numpy-original.svg" width="44" alt="NumPy logo"></a>
</p>
<p align="center">
    <img width="240" height="167" alt="image" src="https://github.com/user-attachments/assets/59fce77c-cd56-4415-9d31-fad3dc36df65" />
</p>

## Camera Field of View and Tesla Obstacle Model

The simulation now visualizes the camera's field of view (FOV) as a cone. The cone changes color depending on whether the camera publisher detects an object within its range of vision, making the camera's detection state visible in the scene.

The previous red rectangular obstacle has been replaced with an imported Tesla model in compressed STL format. Using the vehicle model as an obstacle provides a more representative object for the robot to encounter during the simulation.
<p align="center">
    <img width="200" height="200" alt="image" src="https://github.com/user-attachments/assets/3911ba3d-279e-4c7e-9605-1c7f7c4e1b8d" />
</p>
