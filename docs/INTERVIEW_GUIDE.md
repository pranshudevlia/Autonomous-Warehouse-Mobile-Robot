# Addverb interview preparation

## 60-second explanation (adapt after running the project)

I worked on an educational warehouse AMR simulation using ROS 2 and Python. The warehouse is represented as a known occupancy grid, and the user selects a destination station. A planner node receives the current pose from odometry and uses A* with Manhattan distance to calculate the shortest four-connected grid route. A separate controller node follows cell-centre waypoints by issuing linear and angular velocity commands. The simulator integrates ideal differential-drive motion and publishes odometry feedback. A Matplotlib interface shows the planned path and actual simulated trajectory. The focus is on understanding modular ROS communication and basic autonomous navigation rather than building a production-level robot.

## Read the files in this order

1. `core.py`: warehouse map, A*, angle wrap, pose integration, waypoint controller.
2. `planner.py`: destination and odometry callbacks; Path and OccupancyGrid messages.
3. `controller.py`: subscriptions, 20 Hz control loop, Twist command and timeout.
4. `simulator.py`: Twist subscription, pose updates, collision guard and odometry.
5. `gui.py` and `visualization.py`: station selection, topic display and live plot.
6. `warehouse.launch.py`: starts the nodes together.

## Questions and answers

**What is ROS 2?** Middleware and developer tools for modular robot software. It is not an operating system itself.

**Why use ROS 2 instead of one Python program?** The planner, controller and simulator can execute independently and exchange typed messages. This separation makes it easier to inspect, replace and extend components. A pure Python preview also exists but is not a ROS system.

**What is a node?** A participant in a ROS graph that performs a particular function. This project has four nodes in GUI mode.

**What is a topic?** A named asynchronous communication channel. Publishers send messages and subscribers receive them. `/cmd_vel` is one example.

**What are services and actions?** Services are request/response communication, while actions represent longer tasks with feedback and cancellation. The project uses topics, not services or actions.

**What is DDS?** A communication standard commonly used by ROS 2 middleware for discovery and typed publish/subscribe data transfer. It is not the path-planning algorithm.

**What is QoS?** Quality of Service settings determine delivery behavior. Paths, maps and status use reliable transient-local QoS here so late subscribers can receive the most recent message while the publisher lives.

**What is an occupancy grid?** A discretized map with cells representing occupancy. This implementation uses 0 for free and 100 for occupied. Real ROS grids can also use -1 for unknown.

**How does A* work?** It expands the frontier in increasing order of f=g+h, stores best-known costs, and reconstructs the path from parent pointers after reaching the goal.

**What is Manhattan distance?** The sum of absolute differences of x and y grid coordinates. It is appropriate for four-directional, unit-cost movement.

**Why is A* optimal here?** The heuristic never overestimates remaining grid cost and is consistent. With nonnegative edge costs and this search implementation, the returned grid path is shortest.

**A* vs Dijkstra vs BFS?** Dijkstra prioritizes accumulated cost; A* also uses estimated remaining cost. BFS gives the shortest number of edges for unit-cost graphs. A* can reduce search effort with an informative heuristic; it is not always faster. Tests compare route lengths to BFS.

**What if no path exists?** The planner returns an empty path and the controller stops. Invalid station names are rejected with a status message.

**Is A* collision avoidance?** It plans around known occupied cells; the simulator separately checks the robot's circular footprint. There is no real-time LiDAR or dynamic obstacle detection.

**What happens when a destination changes?** The planner uses current odometry to find the current cell and publishes a new path. The controller resets the waypoint index and follows the new path.

**What is differential drive?** Two independently driven wheels create forward and rotational motion. With wheel separation L, forward velocity v=(v_R+v_L)/2 and angular velocity omega=(v_R-v_L)/L. Our model uses the resulting body velocities directly, not individual motors.

**What does `/cmd_vel` contain?** A geometry_msgs/Twist message. This planar model uses linear.x (m/s) and angular.z (rad/s).

**What is odometry?** An estimate of robot position and orientation over time. In the project it comes from ideal simulation; in hardware it can be estimated using wheel encoders and other sensors, and may drift.

**What is feedback control here?** The controller compares the waypoint with the latest robot pose and chooses v and omega based on distance and heading error. It is proportional control, not a full PID controller.

**Why rotate first?** It reduces cross-track error and corner cutting in the grid aisles. It is simple but can be slower than a smooth trajectory controller.

**What if communication stops?** The simulator times out stale velocity commands, and the controller stops issuing nonzero commands when odometry is stale. This is a basic simulation safeguard, not a certified safety system.

**What are the results?** Eight pure-Python tests passed. The static HOME-to-B route is 21 m versus a 17 m unobstructed Manhattan distance; the model reached the station without a collision in the test. Report live ROS results only after your own verification.

**Why not Nav2/Gazebo?** The project aims to teach core ROS communication, planning and control with minimal dependencies. Nav2 would provide a more complete navigation stack and Gazebo a richer physics simulator.

**How would you extend it for a real warehouse?** Add localization, LiDAR, costmaps, obstacle inflation, local planning, dynamic obstacle handling, industrial safety and fleet task scheduling. Test on physical hardware before deployment.

## Suggested resume text (only after implementation and testing)

**Autonomous Warehouse Mobile Robot Using ROS 2 and A* Path Planning**

*Tech Stack: Python, ROS 2, Ubuntu, NumPy, Matplotlib*

- Developed a 2D warehouse AMR simulation for autonomous navigation between designated material-handling stations.
- Implemented A* path planning on a static occupancy grid using a Manhattan-distance heuristic and validated shortest routes against BFS.
- Integrated modular ROS 2 nodes for path planning, waypoint control, velocity commands and simulated odometry feedback.
- Implemented differential-drive kinematics, waypoint tracking and footprint collision checks in a lightweight simulator.
- Built an interactive visualization interface for destination selection, planned paths and robot trajectory tracking.

Do not claim physical deployment, LiDAR, SLAM, or dynamic obstacle avoidance. If you have only run the standalone preview, describe it as a Python prototype with ROS 2 integration prepared but not yet validated. Be transparent about coding assistance and be ready to explain or modify the code yourself.

## Four-day plan (~1.5–2 hours active per day)

Day 1: Run preview, start WSL/ROS installation, understand nodes/topics.
Day 2: Build and run ROS launch. Trace a goal from publisher to simulator and odometry feedback.
Day 3: Understand A* and differential drive. Modify a shelf or station and rerun tests; document your own results.
Day 4: Practice the 60-second explanation and answer the questions above without looking at notes. Prepare the GitHub link and demo.
