# Classical planning algorithms

Let V and E denote reachable grid vertices and directed edge incidences, L
the longest grid dimension, B the number of rectangular obstacles and N the
number of accepted sampling-tree vertices. Complexity descriptions refer to
this implementation unless explicitly qualified. Grid edges have strictly
positive costs. Exact-arithmetic statements allow for numerical error in
floating-point code.

## Dijkstra

Expand the smallest tentative distance g(u) and update g(v) when
g(u) + c(u,v) is smaller. A min-heap, distance table and parent table support
relaxation and reconstruction. The implicit heuristic is zero. On a finite
graph, Dijkstra is complete and returns an optimal graph path with nonnegative
edge costs. Time is O((V+E) log V) with O(V) auxiliary space on these
bounded-degree grids. This gives a reference for occupancy-grid navigation,
although it can expand much of the reachable map.

## A*

Prioritize f(v) = g(v) + h(v). The grid default scales Manhattan for
four-connectivity and uses a weighted octile lower bound for
cardinal <= diagonal <= 2 × cardinal. For diagonals cheaper than cardinals,
scaled Chebyshev gives a consistent lower bound. Diagonals that cost more
than two cardinals permit scaled Manhattan. The active heap replaces
outdated entries and permits an improved state to reopen. A* is complete
on these grids. It is optimal with an admissible h that is zero at the goal.
Consistency avoids reopenings in exact arithmetic and gives the same
worst-case asymptotic bound as Dijkstra. For an inconsistent heuristic the
work scales with the actual expansions, including repeated states. Auxiliary
space is O(V). A* is a general occupancy-grid baseline and its advantage
depends on how closely the heuristic estimates remaining path cost.

## Greedy Best-First

Prioritize h(v) alone. A heap orders discovered states and each state keeps
its first parent and accumulated cost. The search is complete on the finite
grid and has O((V+E) log V) time and O(V) space. It can find a route quickly
when the heuristic helps, but a misleading heuristic can follow detours.
There is no claimed optimality or suboptimality factor. Use it as a
first-feasible baseline.

## Bidirectional A*

Maintain forward and reverse heaps, parent maps and cost labels. On the
symmetric grid define the balanced potential

```text
p(v) = (h(v, goal) - h(start, v)) / 2
key_forward(v) = g_forward(v) + p(v)
key_reverse(v) = g_reverse(v) - p(v)
```

Consistency makes the reduced cost c(u,v) + p(v) - p(u) nonnegative in the
forward graph and likewise for the corresponding reverse edge. The searches
are Dijkstra searches on those reduced costs, up to constant offsets.
A vertex reached by both sides yields a feasible joined path and a bound μ.
Terminate when the sum of minimum queue keys reaches μ, or one frontier is
exhausted. In the key sum the opposing potential offsets cancel, so the
condition is the two-frontier Dijkstra lower-bound test in original cost
units. This gives completeness and optimality on finite symmetric grids
with the default consistent heuristic. Worst-case time is
O((V+E) log V) and space is O(V). It is useful for single-query navigation
when both endpoints are known, though the extra queue and potential
evaluations can outweigh the reduced search region.

## Jump Point Search

Online JPS prunes symmetric permutations of movements under unit cardinal
and √2 diagonal costs on eight-connected grids. With strict corner
clearance, a straight arrival can create a forced side successor when the
side cell is open and the parallel cell beside its predecessor is blocked.
A forward-side diagonal successor also gets tested for legality. Diagonal
arrival keeps the diagonal and its two cardinal components. Scans stop at
the goal, at a forced straight turn, or when a diagonal scan discovers a
cardinal jump. A* ranks compressed jumps by g plus octile distance. The
reconstructed route expands each jump into adjacent legal cells. The
no-corner-cutting pruning rules preserve an optimal representative of the
symmetric grid paths. The search is complete and graph-optimal under the
supported model. Per expansion, repeated cardinal probes along diagonal
scans can cost O(L²) in the worst case. With V expanded states the
conservative bound is O(V (L² + log V)), with O(V) auxiliary storage.
Open layouts may benefit from fewer heap entries. Scans can dominate
runtime, so an expansion count alone cannot establish a speedup.
[Harabor and Grastien, The JPS Pathfinding System](https://harabor.net/data/papers/harabor-grastien-socs12.pdf)

## Basic Theta*

Expand an A*-ordered heap using Euclidean h. For neighbor v of u, consider
g(u) + Euclidean(u,v) and the alternative
g(parent(u)) + Euclidean(parent(u),v) when visible. The variant here uses
cell centers and strict supercover visibility. Each line-of-sight check
can traverse O(L) cells. For X expansions, bounded degree gives
O(X (L + log V)) time and O(V) auxiliary space. Legal graph steps remain
available, so it is complete for the supported finite grid query. It
often produces shorter paths than adjacency-constrained search, with no
claim of global any-angle optimality or bounded suboptimality. It is
useful when a holonomic robot can execute arbitrary segment headings.
[Nash et al., Theta*](https://ocs.aaai.org/Library/AAAI/2007/aaai07-187.php)

## D* Lite

Store distances to goal g and one-step lookaheads rhs. The goal has rhs = 0.
For other states, rhs(u) = min over successors v of c(u,v) + g(v).
Inconsistent states enter the heap using the lexicographic key
(min(g,rhs) + h(start,u) + km, min(g,rhs)). Moving the start increases km
by the heuristic distance from the previous start. Changed obstacles
update vertices in the surrounding 3 × 3 footprint, including diagonal
clearance dependencies. Repair propagates through predecessors. The
implementation processes ties on the first key component conservatively
to handle floating-point near ties. This can increase repair work.
The stable finite graph objective is a shortest path to the fixed goal
under a consistent heuristic and legal positive costs. Costs and
reachability are checked against fresh Dijkstra plans. Storage is O(V)
for retained labels and active heap entries. One repair has time
O(U log V + P), where U counts all heap operations and affected-vertex
updates and P counts output path edges. Large changes can require work
through much of the map. Its robotics use case is repeated navigation as
a map changes or a robot advances.
[Koenig and Likhachev, D* Lite](https://idm-lab.org/bib/abstracts/Koen02e.html)

## RRT

Sample a point uniformly over the workspace with a configurable chance
of selecting the goal. Find the Euclidean nearest tree vertex and steer
toward the sample by at most the step size. Insert the child only when
its full edge is free. Connect to the goal when a collision-free final
edge is within the step size. Parent pointers reconstruct the first
solution. For M attempted iterations, linear nearest-neighbor search and
rectangle checks cost O(M (N+B)) time with O(N) planner storage. Classical
RRT probabilistic completeness applies under appropriate sampling,
steering and robust feasibility assumptions. Finite budgets can miss
a feasible route and the first path can be inefficient. RRT is a useful
feasibility baseline for continuous local geometry.
[LaValle, Rapidly-Exploring Random Trees](https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf)

## RRT*

Use the same sampling and steering, then consider neighbors within
r(n) = min(step size, γ sqrt(log(n) / n)) in two dimensions. Select the
feasible parent minimizing g(parent) + edge length. Rewire neighbors
whose costs decrease and propagate updated costs to their descendants.
After the full budget, choose the lowest-cost valid goal connector.
Storage is O(N). A conservative bound on this straightforward
implementation is O(M (N² + NB + N + B)) time, allowing up to N rewires
per iteration with O(N) descendant propagation for each. Classical
RRT* asymptotic optimality describes almost-sure convergence under
the paper's sampling, radius, steerability, clearance and cost
assumptions. This implementation includes goal-biased sampling and
a separate point-goal connection procedure. The repository does not
establish a convergence proof for those exact choices or promise
finite-run optimality. It is a quality baseline for off-line planning
when additional computation is available.
[Karaman and Frazzoli, Sampling-based Algorithms for Optimal Motion Planning](https://arxiv.org/abs/1105.1186)

## How to compare guarantees

Completeness means a feasible problem in the supported domain can be
solved. Probabilistic completeness is a limit on the probability of
finding a solution as sampling increases. Optimality refers to the
minimum cost in a specified model. Asymptotic optimality concerns
convergence of cost as the sampling budget tends to infinity.
A bounded-suboptimal result guarantees a cost factor or gap versus an
optimum. This laboratory makes no such claim for Greedy, Theta* or
finite-budget RRT-family runs.
