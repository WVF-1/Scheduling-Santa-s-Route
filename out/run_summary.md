# Santa's Route run summary

Real city coordinates and public-domain Natural Earth boundaries; 100 cities across the showcase map. Great-circle distance, constant 850 km/h speed, zero wind, and population-scaled dwell are used.

## Showcase rankings

| Builder | Distance km | Mission h | Weighted wait h | Compute ms |
|---|---:|---:|---:|---:|
| Cheapest insertion | 156297 | 222.1 | 117.2 | 0.33 |
| Straight-line | 157229 | 223.2 | 91.9 | 0.20 |
| Nearest neighbor | 157492 | 223.5 | 81.1 | 0.01 |
| Least turns | 169856 | 238.1 | 81.0 | 0.18 |
| Hilbert curve | 221680 | 299.0 | 139.2 | 0.07 |
| Snake sweep | 265934 | 351.1 | 125.7 | 0.02 |
| East–West | 308252 | 400.9 | 217.2 | 0.01 |
| North–South | 603476 | 748.2 | 350.8 | 0.01 |
| Random | 840245 | 1026.8 | 619.7 | 0.03 |
| Population ↑ | 850182 | 1038.5 | 803.6 | 0.01 |
| Population ↓ | 850182 | 1038.5 | 234.3 | 0.02 |

## Final route

**Simulated annealing**: 138318 km, 162.7 flight hours, 201.0 mission hours, 106.5 population-weighted wait hours. See `out/santa_route.csv`.

## Experiments

- Builder/improver benchmark rows: 1020 across 30 deterministic instances.
- Weighted-A* samples: 40; exact Held–Karp reference computed for each 12-city case.
- Q-learning drone demo: 100% success over the final 100 training episodes.
- Python comparison rows: 4; route checksums match wherever Python is available.
- All timing axes use ordinary linear scales; no wind model is included.
