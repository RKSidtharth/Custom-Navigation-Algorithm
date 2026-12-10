From the repository root, install requirements.txt in a virtual environment.
Run python -m pytest -q, python -m benchmarks.adaptive_trials, then
python -m examples.navigation_viewer in a graphical session. Blue dots are
expanded nodes and orange dots are frontier nodes. Replay consumes actual
queue events. Green shows the final path; click the grid to edit or move
endpoints. Times measured with tracing enabled include tracing overhead.

On ROS 2 Humble, source the ROS setup and export PYTHONPATH with the repository
root on the path for the ROS Python interpreter. Install NumPy there. Run
colcon build --base-paths ros2, source install/setup.bash, then run
ros2 run adaptive_navigation_ros2 grid_planner. Publish map (OccupancyGrid,
transient-local), start and goal (PoseStamped in map frame), in that order.
Inspect plan (nav_msgs/Path). A full map refresh rebuilds the cache. Unknown
cells are blocked. The bridge accepts axis-aligned maps and plans for a point
robot. Inflate obstacles upstream for the actual robot footprint. Middleware,
RViz and hardware validation remain pending.
