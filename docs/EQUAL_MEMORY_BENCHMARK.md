# Equal-memory eligibility and time

All methods receive the same budget test. The engine graph is sized recursively with object identity deduplication, including its private grid; callable closures and runtime globals are excluded. The envelope is max(current retained state, previous retained state plus traced request allocations). This can double-count overlapping storage; untraced native allocations can also escape it. Absolute resident bytes come from Linux statm; run_* files also include process high-water RSS. Shared source map and runtime are outside the algorithm envelope. No essential D* Lite states were evicted.

| Budget KiB | Fastest eligible sampled setting | Median ms |
|---:|---|---:|
| 64 | cert (capacity 0) | 0.508 |
| 256 | cert (capacity 0) | 0.508 |
| 1024 | cert (capacity 0) | 0.508 |
| 4096 | cert (capacity 0) | 0.508 |
| 16384 | cert (capacity 0) | 0.508 |

See budget_summary.csv for every setting, including ones that exceed a budget. Capacity 0 in this table identifies methods with no configurable ray cache. Cache and route deep size plus actual RSS samples are in bytes_*.csv. Four cache capacities, eight matched streams, 19×19 maps. Increased budget permits another viable configuration; the original D* Lite does not spend spare bytes to gain speed. These are measured feasibility envelopes and timing samples, not allocator-enforced limits.

The independent primary replay measured the exact 20-seed confirmation prefix across all eight families. Maximum estimated envelope was 21,724 bytes for certified JPS and 119,240 bytes for D* Lite over 640 requests per planner. Both fit the preselected 1 MiB algorithm allocation envelope in this replay. Largest observed process RSS was 26,841,088 bytes. This is an empirical bound on these fixtures. It does not qualify either Python process for a whole-device 1 MiB limit.
