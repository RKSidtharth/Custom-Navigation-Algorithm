"""Display a comparison grouped by compatible path domains."""

from benchmarks.benchmark_runner import run


def main():
    rows = run(grid_cases=("multiple_routes",), continuous_cases=("multiple_routes",))
    for row in rows:
        cost = row["path_cost"]
        formatted = f"{cost:.3f}" if cost is not None else "unreachable"
        print(f"{row['domain']:10} {row['algorithm']:20} {formatted:>11} "
              f"{row['planning_time'] * 1000:9.3f} ms")


if __name__ == "__main__":
    main()
