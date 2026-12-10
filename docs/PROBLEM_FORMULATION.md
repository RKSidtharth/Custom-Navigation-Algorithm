# Objective
Minimize total time for a sequence of exact point-robot queries on a changing eight-connected binary occupancy grid. Count initial construction, occupancy updates and searches. Cardinal cost is one, diagonal cost is sqrt(2), both side cells must be clear. Preserve reachability and graph cost relative to Dijkstra. Measure cold and warm latency separately and include failures.
