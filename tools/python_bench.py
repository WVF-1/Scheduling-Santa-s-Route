"""Small standard-library reference for Figure 13; same route rules as Rust."""
import csv
import json
import math
import sys
import time


def load(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))[:30]


def haversine(a, b):
    lat1, lat2 = math.radians(a[1]), math.radians(b[1])
    dlat, dlon = lat2 - lat1, math.radians(b[0] - a[0])
    h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 6371.0088 * 2 * math.atan2(math.sqrt(h), math.sqrt(1 - h))


def checksum(route):
    return sum((i + 1) * (city + 1) for i, city in enumerate(route))


def main(path):
    cities = load(path)
    coords = [(0.0, 89.5)] + [(float(c["longitude"]), float(c["latitude"])) for c in cities]
    n = len(cities)
    d = [[0.0] * (n + 1) for _ in range(n + 1)]
    for i in range(n + 1):
        for j in range(i + 1, n + 1):
            d[i][j] = d[j][i] = haversine(coords[i], coords[j])

    def nearest():
        remaining = list(range(n))
        route, current = [], 0
        while remaining:
            next_city = min(remaining, key=lambda c: d[current][c + 1])
            remaining.remove(next_city)
            route.append(next_city)
            current = next_city + 1
        return route

    def distance(route):
        if not route:
            return 0.0
        return d[0][route[0] + 1] + sum(d[a + 1][b + 1] for a, b in zip(route, route[1:])) + d[route[-1] + 1][0]

    def two_opt(route):
        route = route[:]
        while True:
            changed = False
            for i in range(len(route) - 1):
                for j in range(i + 2, len(route)):
                    a = 0 if i == 0 else route[i - 1] + 1
                    b, c = route[i] + 1, route[j] + 1
                    e = 0 if j + 1 == len(route) else route[j + 1] + 1
                    if d[a][c] + d[b][e] + 1e-8 < d[a][b] + d[c][e]:
                        route[i : j + 1] = reversed(route[i : j + 1])
                        changed = True
                        break
                if changed:
                    break
            if not changed:
                return route

    repeat = 12
    results = []
    for name, func in (("Nearest neighbor", nearest), ("2-opt", lambda: two_opt(nearest()))):
        start = time.perf_counter()
        route = None
        for _ in range(repeat):
            route = func()
        elapsed = (time.perf_counter() - start) * 1000 / repeat
        results.append({"algorithm": name, "elapsed_ms": elapsed, "checksum": checksum(route), "distance_km": distance(route)})
    print(json.dumps({"results": results, "repetitions": repeat}))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "data/cities.csv")
