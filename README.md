# Santa’s Route: Rust Route-Finding Showdown

**Building Data Together** · Rust project

Santa must visit 100 real-world cities and return to the North Pole. This project compares route builders, local improvements, randomized search and exact search on small instances. It reports distance, flight time, population-weighted delivery wait, city-size dwell time and measured compute time.

The map and city coordinates come from Natural Earth. Great-circle distances use a fixed 850 km/h cruise speed with no wind model. Every city adds dwell time based on its population estimate, so large stops take longer. Natural Earth population values are map-scale estimates, not current census totals.

## Run

Install Rust and Cargo, then run from this repository directory:

```powershell
cargo run --release
```

The run writes exactly 14 PNG figures to `figures/` and result files to `out/`. The final waypoint file is `out/santa_route.csv`; it contains the North Pole start, all 100 delivery stops, and the return home, with coordinates, leg distances, headings, speed, dwell and arrival hours. The seed is fixed for repeatable results. Rayon uses two worker threads for the 30-instance benchmark.

Python 3 is used only for Figure 13’s same-input timing comparison. The script uses the Python standard library and verifies route checksums against Rust. If Python is unavailable, the project still builds the other figures and writes benchmark notes in `out/`.

## The 14 figures

1. [North Pole Map](figures/01_north_pole_map.png)
2. [Builder Routes](figures/02_builder_routes.png)
3. [Distance vs Wait](figures/03_distance_vs_wait.png)
4. [Builder Scorecard](figures/04_builder_scorecard.png)
5. [2-Opt Untangles Routes](figures/05_two_opt_untangles.png)
6. [Annealing Cost Curve](figures/06_annealing_cost_curve.png)
7. [Ant Trails Emerge](figures/07_ant_trails_emerge.png)
8. [Weighted A* Tradeoff](figures/08_weighted_astar_tradeoff.png)
9. [Builder–Improver Grid](figures/09_builder_improver_grid.png)
10. [No-Fly Zone Detours](figures/10_no_fly_zone_detours.png)
11. [Drone Learns Detours](figures/11_drone_learns_detours.png)
12. [Quality vs Compute Time](figures/12_quality_vs_compute_time.png)
13. [Rust vs Python Speed](figures/13_rust_vs_python_speed.png)
14. [Santa’s Final Route](figures/14_santas_final_route.png)

Every chart axis is linear, including iteration, compute and mission-time charts.

## Methods and scope

- **Builders:** seeded random, population descending/ascending, north-to-south, east-to-west, snake sweep, straight-line, least-turns and nearest-neighbor. Cheapest insertion and Hilbert ordering are included as extras.
- **Improvers:** 2-opt and Or-opt. Simulated annealing uses a fixed cooling schedule and seed. Ant colony optimization records pheromone trails at three stages.
- **Exact reference:** Held–Karp solves 12-city tours. Weighted A* is compared with that optimum across eight seeded instances and five heuristic weights.
- **Route benchmarks:** builder/improver pairs run over 30 deterministic 25-city samples. The comparison uses each sample’s minimum-spanning-tree lower bound; this is a lower bound, not an exact optimum.
- **Drone inspiration:** a tabular Q-learning agent learns a local grid path around static blocked cells. Figure 10 also uses a visibility graph to route around illustrative rectangles. These are demonstrations, not real legal airspace data or a full drone flight simulator.
- **Final handoff:** `santa_route.csv` is suitable as a waypoint handoff example for the radar-station project.

There is no wind field or wind asymmetry in any route or figure. The map is a real, flat equirectangular view of Earth; route distances are great-circle distances, not distances measured from the flat projection.

## Data and provenance

- `data/cities.csv` is a fixed, reproducible sample of 100 places from [Natural Earth’s populated-places dataset](https://github.com/nvkelso/natural-earth-vector/blob/master/geojson/ne_10m_populated_places_simple.geojson). To rebuild it, run `python tools/prepare_cities.py`; the script downloads the source into ignored `data/source/`.
- `data/world_110m.geojson` contains Natural Earth’s [1:110m country boundaries](https://github.com/nvkelso/natural-earth-vector/blob/master/geojson/ne_110m_admin_0_countries.geojson), used for the world-map figures.
- [Natural Earth’s terms](https://www.naturalearthdata.com/about/terms-of-use/) place the map data in the public domain. Their suggested credit is “Made with Natural Earth.”

The showcase includes global cities, an illustrative North Pole depot and synthetic restricted-area rectangles for teaching route planning. The restriction rectangles do not represent real regulations.

## Output files

- `figures/figure_*.png` — the 14 figures
- `out/santa_route.csv` — final route waypoints
- `out/route_rankings.csv` — showcase builders and route metrics
- `out/instance_results.csv` — 30-instance builder/improver results
- `out/weighted_astar.csv` — exact-reference search comparison
- `out/python_rust_speed.csv` — checksum-verified timing results
- `out/run_summary.md` — run summary
