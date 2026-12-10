# Fourteen-planner competition and experimental direct-route check

Start at docs/ALL_PLANNER_COMPETITION.md. Baseline commit and branch intent are in AUDIT.txt. Run from the repository root with the project Python environment. The suite uses Linux affinity and timers. Development seeds 21–22, evaluation 9101–9108, confirmation 17501–17512. Do not replace the archived evidence when experimenting; use a new checkout.

    python -m experiments.tournament.grid --dev
    python -m experiments.tournament.grid
    python -m experiments.tournament.confirmation
    python -m experiments.tournament.scale
    python -m experiments.tournament.continuous
    python -m experiments.tournament.motion
    python -m experiments.tournament.instrument
    python -m experiments.tournament.cpu
    python -m experiments.tournament.heuristics
    python -m experiments.tournament.analyse
    python -m experiments.tournament.extra_stats
    python -m pytest -q

fixed.csv uses the original endpoints on five requests, with fresh engines only on request zero. fixed_stratified.csv separates cold/warm and reachable/unreachable outcomes. Each grid engine owns its map; construction, edits, route certification where applicable, fallback and returned path materialization are timed. Timing excludes independent oracle checks, world generation, common sensor delivery and record writing. The internal plan_ms field includes certificate evaluation and reconstruction. Instrumentation runs separately. Counter names, combined initialization/update timings, tracing limits and geometry are described in the report.

closed.csv lets each planner choose its own successive start. Episode files retain every outcome. A tick advances one legal grid edge. The same absolute-tick occupancy changes can strike different robot positions. The free_motion experiment instead advances at most one Euclidean cell per tick and checks the entire swept point segment. Grid-based planners connect the fractional pose to an adjacent center and skip a backward connector if the next waypoint is directly visible. The original adapter that stalled is archived in free_motion_original_adapter.csv; the corrected run is in free_motion.csv. Neither controller models differential drive, acceleration, localization or sensor uncertainty.

continuous.csv compares RRT first solution and RRT* first discovery/refined output at equal 10, 50 and 100 ms search budgets, including misses. The deadline is checked at iteration boundaries; one iteration and result construction may overrun. first_ms for RRT* is observed at the next iteration boundary. Corridor geometry is a closed cell square in Cartesian space; grid references were verified against the same rectangles. Continuous path cost and grid-oracle cost are different objectives.

Scale timeouts are right-censored at one second, never counted as measured runtimes for ratio calculations. Primary statistical analysis averages per-seed paired median differences, with percentile bootstrap on seeds. Repeated timings of deterministic map geometry estimate machine variability rather than spatial generalization. Broad closed-loop comparisons use matched environment seeds but each planner can accumulate a different number of requests. Use per-episode outcomes to interpret pooled latency. No hard deadline enforcement except explicit scale and sampling cutoffs. The illustrative grid deadline is 10 ms.
