# Model and measurement assumptions

- Grid coordinates are (row, column). Free cells contain 0 and occupied
  cells contain 1. Diagonal moves require both adjoining cardinal cells
  to be free.
- The default cardinal and diagonal costs are 1 and √2. Grid path length
  measures Euclidean distance through the reconstructed cell centers.
  Other positive movement costs change graph cost while preserving the
  geometric definition of length. JPS only supports the default
  eight-connected model. Theta* uses Euclidean segment costs.
- Continuous coordinates are (x, y). A point robot traverses straight
  segments in a rectangular workspace. Closed rectangular obstacles
  reject contact. Neither domain models robot footprint, dynamics,
  localization uncertainty or execution error.
- Endpoints must be free and within bounds. Seeded random scenarios can
  be disconnected. A sampling planner reports budget exhaustion when
  it cannot find a path.
- Timing uses `perf_counter()` inside planning calls and excludes map
  generation and CSV writing. The one-shot D* Lite API includes state
  construction and a private grid copy. Its stateful `plan()` measures
  the repair and extraction call, with map update time measured
  separately if needed.
- Generated grid nodes count accepted insertions or improvements.
  Maximum OPEN counts active entries. JPS expansions count jump
  states. D* Lite leaves generated-node count blank and reports
  repairs as expansions. Sampling collision-check counts are calls to
  the segment validator and tree sizes are actual vertex counts.
  Inapplicable counters are empty.
