# Architecture

The day-one engine separates map and collision semantics, search algorithms,
deterministic environment generation, and consumers of planner results.

```mermaid
flowchart TD
    CLI["Examples and benchmarks"] --> Planners["Grid and sampling planners"]
    CLI --> Maps["Environment generators"]
    Maps --> Core["Maps and collision geometry"]
    Planners --> Core
    Planners --> Results["Paths and search statistics"]
```

Grid planners return row/column paths. Sampling planners return Cartesian x/y
paths. D* Lite owns a copy of its initial map and applies updates to that copy.
The benchmark and visualization layers can consume the same result contract.
