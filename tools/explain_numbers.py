"""Numbers used to explain two results in the report (no timing, deterministic).

1. Share of cells that lie on a shortest path (g*(v) + d*(v->t) = C*) among the
   cells with g*(v) < C*. A perfect heuristic (k = 1) still has to expand these,
   so this is the floor of the HQ curve: random 1-9, maze, jammed city.
2. Songdo model: mean travel-time ratio of each hour to the night hour (3 h).

Usage: python3 tools/explain_numbers.py
"""
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import landmarks  # noqa: E402
import maps  # noqa: E402
import roads  # noqa: E402

SEEDS = range(2026, 2036)
MAPS = {
    "random 20%, cost 1-9": ("random", dict(wall_ratio=0.2, weighted=True)),
    "maze": ("maze", {}),
    "city, jam 20%": ("city", dict(weighted=True, local_cost=1, jam_arterials=True, jam_ratio=0.2)),
}


def on_shortest_path_share(kind, params, seed):
    case = maps.make_map(kind, 200, seed, endpoints="random", **params)
    grid, start, goal = case.grid, case.start, case.goal
    s = start if isinstance(start, int) else grid.index(start)
    t = goal if isinstance(goal, int) else grid.index(goal)
    from_start = landmarks.distances_from(grid, s)
    to_goal = landmarks.remaining_to_goal(grid, t)
    best = from_start[t]
    on_path = sum(1 for a, b in zip(from_start, to_goal) if a + b == best)
    below = sum(1 for a in from_start if a < best)
    return on_path / below


def main():
    print("Cells on a shortest path / cells with g* < C* (median of 10 maps)")
    for name, (kind, params) in MAPS.items():
        share = statistics.median(on_shortest_path_share(kind, params, s) for s in SEEDS)
        print(f"  {name:22s} {share * 100:6.2f}%")

    print("\nSongdo model: mean edge travel time / night (3 h)")
    net = roads.load_network()
    night = net.costs_at(roads.NIGHT)
    for hour in (3, 6, 7, 8, 9, 10, 12, 15, 17, 18, 19, 21):
        costs = net.costs_at(hour)
        ratio = sum(c / n for c, n in zip(costs, night)) / len(costs)
        print(f"  {hour:2d} h  x{ratio:.2f}")


if __name__ == "__main__":
    main()
