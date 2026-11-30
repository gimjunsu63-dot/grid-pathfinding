# Summary

Computed from `results/*.csv` by `make summary`. Times are medians (ms). Details and charts: [RESULTS.md](RESULTS.md).

## Who is fastest where (experiments A-E)

Only algorithms that returned the optimal path can win a condition; BFS is excluded where costs differ, because its path is more expensive.

| condition | fastest (optimal path) | BFS | Dijkstra | A* | A* speed-up over Dijkstra | A* cells vs Dijkstra | BFS path extra cost |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| random 20%, 50x50 | **A*** | 1.5 | 3.0 | 0.7 | 4.25x | 12% | +0% |
| random 20%, 100x100 | **A*** | 5.9 | 12.9 | 2.9 | 4.42x | 11% | +0% |
| random 20% | **A*** | 24.6 | 56.7 | 7.1 | 7.93x | 8% | +0% |
| random 20%, 400x400 | **A*** | 104.2 | 259.4 | 28.6 | 9.08x | 8% | +0% |
| random 0% | **A*** | 29.9 | 67.4 | 1.1 | 59.25x | 1% | +0% |
| random 10% | **A*** | 26.4 | 60.7 | 5.9 | 10.26x | 6% | +0% |
| random 30% | **A*** | 19.8 | 44.8 | 7.8 | 5.72x | 10% | +0% |
| maze | **BFS** | 7.8 | 12.5 | 15.3 | 0.82x | 99% | +0% |
| maze + loops | **BFS** | 14.1 | 31.8 | 30.2 | 1.05x | 69% | +0% |
| no path | **BFS** | 24.7 | 53.7 | 91.3 | 0.59x | 100% | - |
| U wall | **A*** | 31.1 | 67.3 | 22.8 | 2.96x | 30% | +0% |
| city | **A*** | 6.7 | 14.2 | 2.9 | 4.94x | 15% | +0% |
| random 20%, cost 1-9 | **Dijkstra** | 23.4 | 57.5 | 71.2 | 0.81x | 100% | +42% |
| city, cost 1-9 | **Dijkstra** | 6.7 | 14.9 | 17.4 | 0.86x | 92% | +41% |
| terrain | **Dijkstra** | 29.6 | 73.8 | 91.6 | 0.81x | 100% | +50% |
| random 20%, random ends | **A*** | 19.7 | 44.7 | 2.0 | 22.21x | 3% | +0% |
| random 20%, cost 1-9, random ends | **A*** | 19.0 | 49.4 | 42.8 | 1.15x | 71% | +29% |

- Fastest overall: BFS in 3, Dijkstra in 3, A* in 11 of 17 conditions.
- A* is slower than Dijkstra in 5 of 17 conditions.
- Best case for A*: random 0% (59.3x faster than Dijkstra, 1% of its cells).
- Worst case for A*: no path (1.7x slower than Dijkstra, 100% of its cells).
- BFS ignores costs: where costs differ it is still the quickest to answer, but its path costs up to +50% more (terrain).

## Key numbers

- Growth with map size (log-log slope of time, 1 = proportional): BFS 1.03, Dijkstra 1.07, A* 0.87.
- Time per expanded cell (microseconds): BFS 0.74, Dijkstra 1.69, A* 2.59. A* pays 3.5x BFS per cell, so it must cut cells to win.
- Tie-breaking: up to 100x more cells when ties go to smaller g (random 0%).
- Weighted A* with weight 2: random 20%: 2% of Dijkstra's cells, +12.7% cost; random 20%, cost 1-9: 100% of Dijkstra's cells, +0.1% cost; terrain: 95% of Dijkstra's cells, +1.9% cost; U wall: 27% of Dijkstra's cells, +0.0% cost; city, cost 1-9: 29% of Dijkstra's cells, +2.8% cost.
- Plain-Python heap instead of heapq: 1.68x to 2.22x slower, with exactly the same cells expanded.
- Bidirectional Dijkstra: from 0.0% of Dijkstra's cells (no path) to 100% (maze).
- 8 directions: BFS's path costs up to +0.1% even when every cost is 1 (a diagonal step costs more than a straight one). JPS takes 19% of A*'s cells off the heap (median) but is faster than A* in 3 of 6 maps, because it scans the cells between jump points.
- Traffic jams: with no jams A* is 5.0x faster than Dijkstra; from jams 10% it is slower. At jams 50%, the fastest optimal search is Bidirectional.

## Heuristic quality (main experiment)

| map | Manhattan accuracy | Manhattan cells vs Dijkstra | best landmark count | landmark accuracy | landmark cells vs Dijkstra | landmark speed-up over Dijkstra | queries to pay off precompute |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| random 20%, cost 1-9 | 26% | 74% | 16 | 97% | 2.9% | 9.5x | 17 |
| maze | 9% | 99% | 4 | 99% | 30.6% | 2.2x | 12 |
| city, jams 20% | 36% | 59% | 8 | 92% | 6.6% | 7.1x | 11 |

- Landmarks need precomputation (one Dijkstra per landmark), so they pay off only when the same map answers several queries; see the last column.

## Dynamic traffic (old landmarks vs recomputed)

- Jams appear (costs only rise): old landmarks were optimal in every run; their accuracy fell 91%, 88%, 83%, 72%, 51%, 39% (no change -> +50%), and at +50% they took 14.1 ms vs Dijkstra 10.3 ms and recomputed landmarks 2.0 ms. Recomputing (133 ms) paid off after 221 / 72 / 38 / 15 / 11 queries (+1% / +3% / +10% / +30% / +50%).
- Jams clear (some costs fall): old landmarks overestimated in 97% of cells at 50% cleared; queries answered with a longer path: 7%, 10%, 47%, 83%, 87% (cleared 1%, 3%, 10%, 30%, 50%), worst +18.5% cost. Fast, but no longer correct.

## Landmark placement

- Speed-up over Dijkstra. random 20%, cost 1-9: best farthest with 4 (5.7x), corners with 8 (7.8x), random with 4 2.8x; maze: best corners with 4 (1.6x), corners with 8 (1.4x), random with 4 1.5x; city, jams 20%: best corners with 4 (5.2x), farthest with 8 (6.4x), random with 4 2.2x.

## Real road map (Songdo, OpenStreetMap)

- Morning peak 8h: Dijkstra 2.9 ms, A* + straight line 3.3 ms (accuracy 20%), landmarks measured that hour 0.6 ms (accuracy 86%, 4.7x faster than Dijkstra).
- Landmarks measured at night were optimal at every hour; at 8h their accuracy was 54% and they took 2.7 ms.
- Landmarks measured at 8h, used at 3h (lighter traffic): 96% of points overestimated, 70% of queries got a longer route (worst +18.9%).

## Trips from Yonsei University (real road map)

- 8h, 30 trips from the campus: Dijkstra 2.8 ms, A* + straight line 2.8 ms, landmarks measured that hour 0.7 ms (4.0x faster than Dijkstra).
- Landmarks measured at 8h: used at 3h, 33% of trips got a longer route (worst +19.4%); used at 18h, 0% of trips got a longer route. Landmarks measured at night: optimal at every hour.

## Landmarks per time band (real road map)

- 8h, traffic = model: landmarks measured now 0.81 ms, time band 1.70 ms, night 3.32 ms, Dijkstra 2.81 ms.
- Traffic up to 10% off the model, longer routes over all hours: measured now 7.5%, night 0.6%, time band 3.3%, time band with margin 0.0%.

## Measurement noise

- IQR / median, same map 30 runs: BFS 15.9%, Dijkstra 14.0%, A* 13.1%.
