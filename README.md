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

## Project Flow

```mermaid
flowchart TD
    START(["Simulation start"]):::start

    subgraph Environment["1. Environment and launch"]
        DOCKER["Docker<br/>ROS Noetic + dependencies"]:::process
        LAUNCH["simulation.launch"]:::process
        WORLD["TurtleBot3 robot<br/>Gazebo / fake simulation"]:::process
        DOCKER --> LAUNCH --> WORLD
    end

    subgraph Mapping["2. Stochastic map generation"]
        MAP["StochasticMapROS node"]:::process
        HASH["Spatial hashing<br/>Seeded 50 × 50 grid"]:::process
        KRUSKAL["Kruskal + Union-Find<br/>Carved guaranteed corridors"]:::algorithm
        GRID["OccupancyGrid<br/>Free: 0 / Wall: 100"]:::process

        MAP --> HASH --> KRUSKAL --> GRID
    end

    subgraph Planning["3. Initial path planning"]
        DSTAR_INIT["D* Lite initialization<br/>Start (0,0) → Goal (49,49)"]:::algorithm
        ROUTE["Publish /planned_path"]:::topic
        GRID --> DSTAR_INIT --> ROUTE
    end

    subgraph Runtime["4. ROS runtime loop"]
        ODOM["/odom"]:::topic
        FOLLOWER["Autopilot follower<br/>Pure pursuit controller"]:::process
        CMD["/cmd_vel"]:::topic
        VISION["Vision detector<br/>Synthetic camera frame"]:::process
        HSV["HSV segmentation<br/>Contour detection"]:::algorithm
        DETECTED["/detected_obstacles"]:::topic

        ROUTE --> FOLLOWER
        WORLD --> ODOM --> FOLLOWER
        FOLLOWER --> CMD --> WORLD
        ROUTE --> VISION
        ODOM --> VISION
        VISION --> HSV --> DETECTED
    end

    subgraph Replanning["5. Dynamic obstacle replanning"]
        UPDATE["Map node converts Point<br/>to grid coordinates"]:::process
        VALID{"Obstacle is valid?"}:::decision
        REPLAN["D* Lite incremental update<br/>Repair from robot position"]:::algorithm
        VALID_ROUTE{"A new route exists?"}:::decision
        REVERT["Restore previous cost<br/>Keep existing route"]:::warning
        PUBLISH["Publish revised path<br/>Add Tesla marker"]:::topic

        DETECTED --> UPDATE --> VALID
        VALID -->|No| REVERT
        VALID -->|Yes| REPLAN --> VALID_ROUTE
        VALID_ROUTE -->|No| REVERT
        VALID_ROUTE -->|Yes| PUBLISH
        PUBLISH --> ROUTE
    end

    subgraph Visualization["6. Visualization"]
        RVIZ["RViz"]:::process
        MAPVIEW["Occupancy grid"]:::topic
        WALLS["3D wall markers"]:::topic
        DYN["Dynamic obstacle markers"]:::topic
        ISOLATED["Isolated-zone markers"]:::topic
        FOV["Camera FOV cone"]:::topic

        GRID --> MAPVIEW --> RVIZ
        GRID --> WALLS --> RVIZ
        PUBLISH --> DYN --> RVIZ
        GRID --> ISOLATED --> RVIZ
        VISION --> FOV --> RVIZ
    end

    START --> Environment
    Environment --> Mapping

    classDef start fill:#C084FC,stroke:#E9D5FF,stroke-width:3px,color:#150B2E;
    classDef process fill:#24123F,stroke:#A78BFA,stroke-width:2px,color:#F5F3FF;
    classDef algorithm fill:#4C1D95,stroke:#C4B5FD,stroke-width:2px,color:#FFFFFF;
    classDef topic fill:#312E81,stroke:#818CF8,stroke-width:2px,color:#FFFFFF;
    classDef decision fill:#581C87,stroke:#D8B4FE,stroke-width:2px,color:#FFFFFF;
    classDef warning fill:#3F1D2E,stroke:#F472B6,stroke-width:2px,color:#FFFFFF;

    style Environment fill:#120D1F,stroke:#7C3AED,stroke-width:2px,color:#DDD6FE
    style Mapping fill:#120D1F,stroke:#7C3AED,stroke-width:2px,color:#DDD6FE
    style Planning fill:#120D1F,stroke:#7C3AED,stroke-width:2px,color:#DDD6FE
    style Runtime fill:#120D1F,stroke:#7C3AED,stroke-width:2px,color:#DDD6FE
    style Replanning fill:#120D1F,stroke:#7C3AED,stroke-width:2px,color:#DDD6FE
    style Visualization fill:#120D1F,stroke:#7C3AED,stroke-width:2px,color:#DDD6FE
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
| `/isolated_zones_3d` | `visualization_msgs/Marker` | Translucent `CUBE_LIST` overlay for traversable cells unreachable from the configured hospital locations. |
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

The graph methods in the implementation connect sampled maze landmarks into traversable corridors, find routes through the occupancy grid, incrementally replan around dynamic obstacles, and support emergency-station assignment to incidents. The ROS computation graph is the communication architecture for running components; it is not itself a pathfinding or graph-matching algorithm.

| Algorithm or method | Where it is used | Purpose and implementation status |
| --- | --- | --- |
| Kruskal's algorithm | `src/mazeMapping.py`, `Map.kruskal` | Builds a minimum spanning tree over sampled landmarks using Manhattan-weighted candidate edges. An edge is carved only when it joins different components. |
| Union-Find (disjoint-set) | `src/mazeMapping.py`, inside `Map.kruskal` | Tracks which landmarks are already connected while Kruskal processes edges. `find` uses path compression; accepted edges merge components. The accepted landmark edges are converted to horizontal and vertical carved corridors. |
| A* search | `src/pathfinding_engine.py`, `a_star`; wrapped by `StochasticMapROS.path_finding` | Provides a route-search helper using four-directional neighbors, Manhattan distance, terrain traversal cost, and a wall-proximity penalty from the Brushfire distance map. It is not used by the current ROS initialization and dynamic-replanning flow, which uses D* Lite. `has_clearance` still rejects obstacle cells and identifies when the preferred one-cell clearance is unavailable; in that case, the safety penalty is at least 0.5. |
| D* Lite | `src/d_star_lite.py`, `DStarLite`; used by `simulation/stocasticMapROS.py` | Computes the initial route and updates it when a detected obstacle changes a cell's traversability. It uses four-directional neighbors, Manhattan distance, and the `g`/`rhs` values and priority queue to repair the route incrementally from the robot's current grid position. In this implementation, traversable cells have unit cost and occupied cells are impassable. |
| Brushfire / multi-source BFS distance transform | `src/pathfinding_engine.py`, `bushfire_distance_bfs`; called by `a_star` | Seeds the BFS queue with every obstacle cell at distance 0, then propagates through free cells in four directions. The resulting map gives each reachable free cell its grid distance to the nearest wall. A* uses it to penalize paths near walls and favor cells farther into a corridor; it complements `has_clearance` rather than replacing it. |
| Breadth-first search (BFS) for connectivity | `src/connectivity_analyzer.py`, `ConnectivityAnalyzer.bfs_reachable` and `find_connected_components` | Traverses the four-neighbor graph of free cells to find connected components and determine which cells are reachable from configured hospital locations. |
| Depth-first search (DFS) | `src/connectivity_analyzer.py`, `ConnectivityAnalyzer.dfs_explore` | Provides an iterative traversal of a free-cell component. It is implemented as an exploration helper but is not called by the current ROS flow. |
| Isolated-zone detection | `src/connectivity_analyzer.py`, `ConnectivityAnalyzer.find_isolated_zones`; called by `StochasticMapROS.update_connectivity_zones` | Combines BFS reachability from `(0,0)`, `(25,25)`, and `(49,49)`. Free cells not reached from any configured location are logged and published as a translucent purple floor overlay in RViz, both after initial map generation and after an accepted dynamic-obstacle update. |
| Dijkstra's shortest-path algorithm | `src/dispatch_matching.py`, `EmergencyDispatchMatcher.dijkstra_shortest_path` | Computes a minimum-cost four-neighbor route between each station and incident, using traversable cell costs and returning both distance and path. |
| Bipartite graph validation | `src/dispatch_matching.py`, `EmergencyDispatchMatcher.is_bipartite_graph` | Uses BFS two-coloring to check whether a supplied graph is bipartite. This helper is implemented but is not called by the assignment methods. |
| Maximum bipartite matching (DFS augmenting paths) | `src/dispatch_matching.py`, `EmergencyDispatchMatcher.max_bipartite_matching` | Finds a maximum-cardinality pairing of stations and reachable incidents by searching augmenting paths; also returns matched and unmatched station indexes. |
| Hungarian algorithm (minimum-cost assignment) | `src/dispatch_matching.py`, `EmergencyDispatchMatcher.optimal_cost_assignment` | Builds station-to-incident costs from Dijkstra distances and solves a rectangular minimum-cost assignment, returning finite-cost assignments, their total cost, cached routes, and reachability adjacency. Its current implementation assumes the number of stations does not exceed the number of incidents. This module is not connected to the ROS runtime. |
| Spatial hashing | `src/mazeMapping.py`, `space_hashing` | Assigns obstacle or free-cell costs from coordinates and a seed. This produces the stochastic occupancy grid; it is a deterministic spatial sampling method for a given seed, not a graph-search algorithm. |
| HSV color segmentation and contour detection | `simulation/vision_detector.py`, `VisionDetector.detect_obstacles` | Uses OpenCV to threshold orange regions in the generated image and find contours larger than 500 pixels. This is a computer-vision method, not a graph-search algorithm; a detection is reported to ROS so D* Lite can replan around the corresponding simulated obstacle. |

The Brushfire distance transform is a multi-source BFS used to compute wall clearance; it is not a Wavefront path-planning search. The emergency-dispatch matching and assignment methods are implemented in a standalone module, but are not yet integrated into the ROS runtime. The HSV and contour-based detector is listed as a related method because it supplies the dynamic obstacle updates, but it does not search a graph. These methods are distinct from ROS topic connections, which associate publishers and subscribers by topic name and message type.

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

## Connected Components and Isolated Zones

The map node now checks free-cell connectivity with `ConnectivityAnalyzer`. It builds an adjacency list in which each traversable grid cell is connected to its traversable orthogonal neighbors. BFS counts the connected components and computes the cells reachable from three configured hospital locations: `(0,0)`, `(25,25)`, and `(49,49)`. Any traversable cell not reached from one of those locations is classified as isolated; the node logs the component and isolated-cell counts.

The analysis runs after the initial map and route are published, and again after a detected dynamic obstacle has been accepted and the route replanned. RViz displays the resulting cells as a translucent purple `CUBE_LIST` floor overlay on `/isolated_zones_3d`. The analyzer also implements iterative DFS for exploring a component, although the current ROS update uses BFS.

## Emergency Dispatch Matching and Assignment

`src/dispatch_matching.py` provides an `EmergencyDispatchMatcher` for assigning stations to incidents over the traversable grid. For each station-incident pair, Dijkstra's algorithm uses the four-directional grid and cell traversal costs to compute a shortest-path cost and cache the route; occupied cells are impassable. Reachable pairs form a bipartite adjacency list.

The module includes a BFS two-coloring helper to validate a supplied bipartite graph, a DFS augmenting-path algorithm to find a maximum-cardinality station-to-incident matching, and a Hungarian-algorithm implementation to minimize total route cost. The current Hungarian implementation expects no more stations than incidents. The assignment method returns the finite-cost assignments, total cost, cached paths, and reachability graph. These methods are implemented as a standalone utility and are not currently invoked by the ROS simulation.
