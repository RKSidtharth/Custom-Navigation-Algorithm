# Performance acceptance

Held-out confirmation: 20 seeds, three repetitions, eight map families, eligible requests require a changed start along a reachable previous route and one newly occupied cell. Selection uses the independent schedule before executing any method. Goal fixed. Includes update, returned path and fallback cost. Pooled quantiles are descriptive.

| Planner | Requests | Mean ms | Median ms | P95 ms | P99 ms |
|---|---:|---:|---:|---:|---:|
| cert | 687 | 0.6337 | 0.1728 | 3.4264 | 5.7055 |
| cert_astar | 687 | 0.8546 | 0.1767 | 4.5347 | 8.1203 |
| guarded_dstar | 687 | 2.9524 | 0.8148 | 16.6192 | 36.3736 |
| dstar | 687 | 3.4316 | 1.4028 | 16.2007 | 36.2772 |
| all_lengths | 687 | 1.1672 | 1.0912 | 2.6298 | 3.5304 |

Pooled median reduction 87.7%. Median paired seed reduction 87.8% (seed-block bootstrap 95% interval 86.4–88.1%). Exact two-sided sign-test p=1.90735e-06. Repetitions are not independent seeds. Same feasibility and oracle costs on every request. The software latency part of the primary gate passed.

See EQUAL_MEMORY_BENCHMARK.md for the separately measured budget. The envelope is empirical. A process-wide 1 MiB cap is infeasible with this interpreter. Actual robot suitability is unresolved.

The matching allocation replay passed the sampled 1 MiB algorithm-envelope criterion for both methods. Reachability was 522/687 per method; all 165 unreachable answers matched the oracle. The 687 observations correspond to 229 eligible motion requests repeated three times. Deadline frequency, means and tail values appear in primary_summary.csv.

Motion sensitivity: rerunning 687 requests per policy on D* Lite-selected robot steps gave median/P95 0.224/3.719 ms for the new policy, 1.004/12.062 ms for stock D* Lite and 0.126/11.848 ms for deferred guarded D* Lite. The latter wins median on this trace; the new method wins P95. No general superiority over a guarded incremental planner is established.
