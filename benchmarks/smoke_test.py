"""Exercise all nine planners and verify expected smoke outcomes."""

from .benchmark_runner import run


def main():
    samples = list(run(grid_cases=("empty",), continuous_cases=("empty", "blocked")))
    for sample in samples:
        expected = sample["scenario"] != "blocked"
        if sample["success"] != expected:
            raise RuntimeError(f"unexpected smoke result {sample}")
    print(f"{len(samples)} smoke workloads passed")


if __name__ == "__main__":
    main()
