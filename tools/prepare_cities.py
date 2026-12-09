"""Rebuild the fixed 100-city sample from Natural Earth's public-domain places."""
import csv
import json
import random
import urllib.request
from pathlib import Path

SOURCE = "https://raw.githubusercontent.com/nvkelso/natural-earth-vector/master/geojson/ne_10m_populated_places_simple.geojson"
RAW = Path("data/source/populated_places.geojson")
OUTPUT = Path("data/cities.csv")


def main():
    RAW.parent.mkdir(parents=True, exist_ok=True)
    if not RAW.exists():
        urllib.request.urlretrieve(SOURCE, RAW)
    features = json.loads(RAW.read_text(encoding="utf-8"))["features"]
    rows = []
    for feature in features:
        p = feature["properties"]
        coords = feature["geometry"]["coordinates"]
        population = p.get("pop_max")
        if not isinstance(population, (int, float)) or population < 100_000 or len(coords) < 2:
            continue
        lon, lat = coords[:2]
        if not (-180 <= lon <= 180 and -60 <= lat <= 85):
            continue
        name, country = p.get("nameascii") or p.get("name"), p.get("adm0name") or ""
        if name and country:
            rows.append({"name": name, "country": country, "longitude": lon, "latitude": lat,
                         "population_estimate": int(population), "id": p.get("ne_id")})
    rows.sort(key=lambda x: (-x["population_estimate"], x["country"], x["name"]))
    selected = rows[:55]
    used = {x["id"] for x in selected}
    used_names = {(x["name"], x["country"]) for x in selected}
    cells = {}
    for row in rows[55:]:
        if row["id"] in used or (row["name"], row["country"]) in used_names or row["population_estimate"] > 3_000_000:
            continue
        cell = (int((row["longitude"] + 180) // 30), int((row["latitude"] + 60) // 20))
        cells.setdefault(cell, []).append(row)
    rng = random.Random(20261209)
    for values in cells.values():
        rng.shuffle(values)
    order = list(cells)
    rng.shuffle(order)
    while len(selected) < 100:
        for cell in order:
            if cells[cell]:
                selected.append(cells[cell].pop())
                if len(selected) == 100:
                    break
    selected.sort(key=lambda x: (x["country"], x["name"]))
    with OUTPUT.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["name", "country", "longitude", "latitude", "population_estimate"])
        for city in selected:
            writer.writerow([city["name"], city["country"], f'{city["longitude"]:.6f}',
                             f'{city["latitude"]:.6f}', city["population_estimate"]])
    print(f"Wrote {len(selected)} cities to {OUTPUT}")


if __name__ == "__main__":
    main()
