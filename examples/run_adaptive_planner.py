from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from environments.grid_generator import generate

if __name__ == "__main__":
    for case in ("empty", "maze", "random"):
        world, start, goal = generate(case)
        engine = AdaptivePlanner(world)
        for query in range(2):
            result = engine.plan(start, goal)
            print(case, query, result.success, result.path_cost, engine.hits)
