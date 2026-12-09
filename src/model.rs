use rand::{rngs::StdRng, seq::SliceRandom, SeedableRng};
use serde::Deserialize;
use std::{error::Error, path::Path};

pub const DEPOT: (f64, f64) = (0.0, 89.5);
pub const CRUISE_KMH: f64 = 850.0;

#[derive(Clone, Debug, Deserialize)]
pub struct City {
    pub name: String,
    pub country: String,
    pub longitude: f64,
    pub latitude: f64,
    pub population_estimate: u64,
}

#[derive(Clone, Debug)]
pub struct Problem {
    pub cities: Vec<City>,
    // Matrix index 0 is the North Pole; city i is stored at matrix index i + 1.
    pub distances: Vec<Vec<f64>>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RouteMetrics {
    pub distance_km: f64,
    pub flight_hours: f64,
    pub mission_hours: f64,
    pub weighted_wait_hours: f64,
}

pub fn load_cities(path: &Path) -> Result<Vec<City>, Box<dyn Error>> {
    let mut rdr = csv::Reader::from_path(path)?;
    let mut cities = Vec::new();
    for row in rdr.deserialize() {
        let city: City = row?;
        if city.name.trim().is_empty() || city.country.trim().is_empty()
            || !city.longitude.is_finite() || !city.latitude.is_finite()
            || !(-180.0..=180.0).contains(&city.longitude)
            || !(-90.0..=90.0).contains(&city.latitude) || city.population_estimate == 0
        { return Err(format!("invalid city row: {}", city.name).into()); }
        cities.push(city);
    }
    if cities.len() < 12 { return Err("the city file must contain at least 12 cities".into()); }
    Ok(cities)
}

pub fn make_problem(all: &[City], indices: &[usize]) -> Result<Problem, Box<dyn Error>> {
    if indices.len() < 2 { return Err("a route needs at least two delivery cities".into()); }
    let mut cities = Vec::with_capacity(indices.len());
    for &i in indices {
        let c = all.get(i).ok_or_else(|| format!("city index {i} is out of range"))?;
        cities.push(c.clone());
    }
    let n = cities.len() + 1;
    let coords = std::iter::once(DEPOT).chain(cities.iter().map(|c| (c.longitude, c.latitude))).collect::<Vec<_>>();
    let mut distances = vec![vec![0.0; n]; n];
    for i in 0..n { for j in (i + 1)..n {
        let d = haversine_km(coords[i], coords[j]);
        distances[i][j] = d; distances[j][i] = d;
    }}
    Ok(Problem { cities, distances })
}

pub fn showcase_problem(all: &[City]) -> Result<Problem, Box<dyn Error>> {
    let ids: Vec<usize> = (0..all.len()).collect();
    make_problem(all, &ids)
}

pub fn random_problem_indices(total: usize, n: usize, seed: u64) -> Vec<usize> {
    let mut idx: Vec<usize> = (0..total).collect();
    idx.shuffle(&mut StdRng::seed_from_u64(seed));
    idx.truncate(n.min(total));
    idx
}

pub fn random_problem_seeds(total: usize, n: usize, count: usize, seed: u64) -> Vec<Vec<usize>> {
    (0..count).map(|i| random_problem_indices(total, n, seed.wrapping_add(i as u64 * 7919))).collect()
}

pub fn haversine_km(a: (f64, f64), b: (f64, f64)) -> f64 {
    let (lat1, lat2) = (a.1.to_radians(), b.1.to_radians());
    let dlat = lat2 - lat1;
    let dlon = (b.0 - a.0).to_radians();
    let h = (dlat / 2.0).sin().powi(2) + lat1.cos() * lat2.cos() * (dlon / 2.0).sin().powi(2);
    6371.0088 * 2.0 * h.sqrt().atan2((1.0 - h).sqrt())
}

pub fn city_coord(problem: &Problem, node: usize) -> (f64, f64) {
    if node == 0 { DEPOT } else { let c = &problem.cities[node - 1]; (c.longitude, c.latitude) }
}

pub fn route_distance(problem: &Problem, route: &[usize]) -> f64 {
    if route.is_empty() { return 0.0; }
    let mut total = problem.distances[0][route[0] + 1];
    for pair in route.windows(2) { total += problem.distances[pair[0] + 1][pair[1] + 1]; }
    total + problem.distances[*route.last().unwrap() + 1][0]
}

pub fn metrics(problem: &Problem, route: &[usize]) -> RouteMetrics {
    if route.is_empty() { return RouteMetrics::default(); }
    let distance_km = route_distance(problem, route);
    let flight_hours = distance_km / CRUISE_KMH;
    let mut elapsed = 0.0;
    let mut weighted_arrival = 0.0;
    let mut population_total = 0.0;
    let mut current = 0usize;
    for &city_id in route {
        elapsed += problem.distances[current][city_id + 1] / CRUISE_KMH;
        let city = &problem.cities[city_id];
        let population = city.population_estimate as f64;
        weighted_arrival += elapsed * population;
        population_total += population;
        elapsed += dwell_hours(city.population_estimate);
        current = city_id + 1;
    }
    // Include the final flight home in mission time, but no extra city dwell.
    elapsed += problem.distances[current][0] / CRUISE_KMH;
    RouteMetrics { distance_km, flight_hours, mission_hours: elapsed, weighted_wait_hours: weighted_arrival / population_total.max(1.0) }
}

pub fn dwell_hours(population: u64) -> f64 {
    // Bigger delivery stops take longer: a short base visit plus a concave city-size load.
    0.15 + 0.12 * ((population as f64 / 1_000_000.0).sqrt())
}

pub fn mst_lower_bound(problem: &Problem) -> f64 {
    let n = problem.distances.len();
    let mut selected = vec![false; n];
    let mut best = vec![f64::INFINITY; n];
    best[0] = 0.0;
    let mut total = 0.0;
    for _ in 0..n {
        let next = (0..n).filter(|&i| !selected[i]).min_by(|&a, &b| best[a].total_cmp(&best[b])).unwrap();
        selected[next] = true;
        total += best[next];
        for j in 0..n { if !selected[j] && problem.distances[next][j] < best[j] { best[j] = problem.distances[next][j]; } }
    }
    total
}

pub fn greedy_nearest(problem: &Problem, remaining: &[usize]) -> Vec<usize> {
    let mut todo = remaining.to_vec();
    let mut route = Vec::with_capacity(todo.len());
    let mut current = 0usize;
    while !todo.is_empty() {
        let (pos, &next) = todo.iter().enumerate().min_by(|(_, a), (_, b)| problem.distances[current][**a + 1].total_cmp(&problem.distances[current][**b + 1])).unwrap();
        route.push(next); todo.remove(pos); current = next + 1;
    }
    route
}
