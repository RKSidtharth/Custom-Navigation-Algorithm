# Day 2 metric definitions

| Measurement | Definition and limits |
| --- | --- |
| Runtime | Elapsed time reported by the unprofiled planner. Grid generation is separate. D* Lite repair and update application have separate fields. |
| Instrumentation overhead | `profile_s` spans the instrumented rerun, tracing setup and profile collection. Compare against the paired unprofiled planning time as an end-to-end measurement cost. |
| Component calls and seconds | cProfile call counts and cumulative times. Components can nest. Queue pop includes queue peek and grid step includes occupancy. These values cannot be added to make a time budget. The geometry bucket also includes geometric distance calls used outside heuristic ranking. |
| Expanded, generated, OPEN peak | Native algorithm counters. Generated can include improved entries. JPS expansions are jumps. D* Lite expansions count repair operations. OPEN peak reflects the active frontier. |
| Unique popped and repeat pops | Unique positions popped across both directions and additional pops of an equal state on the same heap. Includes goal pops and D* Lite rekeys. |
| Off-path pops | Coordinate not among returned vertices, conditional on success. For Theta* this is waypoint membership, and for JPS it is compared against the expanded output path. These counts do not establish avoidable work. |
| Queue replacements and stale entries | Replacements of active keys, physically popped obsolete entries, obsolete entries discarded through compaction and peak observed physical heap width. Bidirectional physical peak is the maximum of either single heap. |
| Grid step calls | Attempts to take a neighbor step, whether legal or illegal. On JPS it includes recursive component scans and failed boundary checks. |
| Collision and visibility | Full segment checks and rejected checks. Profiling captures inclusive check time. Rewires are successful changes, as counted by calls to the rewire routine. |
| Memory | Peak and returned live Python allocations in a separate tracemalloc run. Map generation and interpreter baseline are outside the scope. A retained path or tree contributes to live bytes. Process RSS and native allocation were not measured. |
| D* Lite repair profile | Vertex-update calls include edit and repair phases. Unchanged finite labels count equal-valued entries common to the pre-edit and post-repair g maps. This is an endpoint observation and may include labels recomputed to the same value. |
| Heuristic slack | Reference remaining grid cost minus heuristic for unique popped cells with finite reference distance. The offline goal-rooted query stays outside planner and timing. The reported tie rate rounds heuristic values to nine decimals. |
| Missing metrics | Queue traces do not recover full discovered or CLOSED histories. Duplicate encounters, exact relaxation attempts, geometry of off-path states, candidate rewire attempts, and causally attributable heuristic expansions are unmeasured. Blanks represent inapplicable or unsampled metrics. |
