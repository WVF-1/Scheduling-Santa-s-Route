mod algorithms;
mod drone;
mod model;
mod plots;
mod search;
mod world;

use algorithms::{anneal,ant_colony,build_route,improve_route,NamedBuilder,NamedImprover,TourBuilder,TourImprover,BUILDERS};
use model::{greedy_nearest,load_cities,make_problem,metrics,mst_lower_bound,route_distance,showcase_problem,City,Problem,RouteMetrics,CRUISE_KMH,DEPOT};
use rayon::prelude::*;
use serde::Deserialize;
use std::{collections::HashMap,error::Error,fs,path::PathBuf,process::Command,time::Instant};
use world::load_world;

const SEED:u64=20261209;

#[derive(Clone,Debug)]
pub struct RouteResult{pub name:String,pub route:Vec<usize>,pub metrics:RouteMetrics,pub compute_ms:f64}
#[derive(Clone,Debug)]
pub struct BenchRun{pub instance:usize,pub builder:String,pub improver:String,pub distance_km:f64,pub mission_hours:f64,pub weighted_wait_hours:f64,pub gap_pct:f64,pub compute_ms:f64}
#[derive(Debug,Deserialize)]
struct PyBench{results:Vec<PyResult>}
#[derive(Debug,Deserialize)]
struct PyResult{algorithm:String,elapsed_ms:f64,checksum:i64,distance_km:f64}

fn main()->Result<(),Box<dyn Error>>{
    let args:Vec<String>=std::env::args().collect();
    if args.iter().any(|x|x=="--help"||x=="-h"){
        println!("Santa's Route: Rust route-finding showdown\n\nUsage: cargo run --release -- [--cities PATH] [--world PATH] [--output DIR]\n\nDefaults: data/cities.csv, data/world_110m.geojson, figures/ and out/\nAll chart axes use linear scales. No wind model is used.");return Ok(());
    }
    let cities_path=arg_path(&args,"--cities","data/cities.csv");
    let world_path=arg_path(&args,"--world","data/world_110m.geojson");
    let out_dir=arg_path(&args,"--output","out");
    let figure_dir=PathBuf::from("figures");
    fs::create_dir_all(&out_dir)?;fs::create_dir_all(&figure_dir)?;
    plots::init_fonts();
    let cities=load_cities(&cities_path)?;let map=load_world(&world_path)?;
    if cities.len()!=100{return Err(format!("expected exactly 100 showcase cities, found {}",cities.len()).into());}
    println!("Loaded {} real cities across {} countries; Natural Earth world borders: {} line segments.",cities.len(),cities.iter().map(|c|c.country.as_str()).collect::<std::collections::HashSet<_>>().len(),map.borders.len());
    println!("Fixed speed {:.0} km/h, no wind, city-size dwell enabled; seed {SEED}.",CRUISE_KMH);

    let showcase=showcase_problem(&cities)?;
    let mut builder_results=Vec::new();
    for name in BUILDERS{
        let builder=NamedBuilder(name);let t=Instant::now();let route=builder.build(&showcase,SEED);let compute=t.elapsed().as_secs_f64()*1000.0;
        builder_results.push(RouteResult{name:builder.name().to_string(),metrics:metrics(&showcase,&route),route,compute_ms:compute});
    }
    let nearest=builder_results.iter().find(|r|r.name=="Nearest neighbor").unwrap().route.clone();
    let mut anneal_route=nearest.clone();improve_route("2-opt",&showcase,&mut anneal_route);
    let (annealed,anneal_trace)=anneal(&showcase,&anneal_route,SEED^0xA11CE,12_000);
    let anneal_result=RouteResult{name:"Simulated annealing".to_string(),metrics:metrics(&showcase,&annealed),route:annealed,compute_ms:0.0};

    let sample_indices=model::random_problem_indices(cities.len(),25,SEED);
    let aco_problem=make_problem(&cities,&sample_indices)?;
    let (_aco_route,pheromone)=ant_colony(&aco_problem,SEED^0xAC0,60,22);

    let bench_runs=benchmark_matrix(&cities)?;
    let search_results=search_experiments(&cities)?;
    let drone_result=drone::train_drone(SEED^0xD20E);
    let py_results=python_benchmark(&cities_path,&cities)?;

    let mut all_candidates=builder_results.clone();
    for name in BUILDERS{
        let mut r=build_route(name,&showcase,SEED^0xB017);
        let mut improved=r.clone();let t=Instant::now();let improver=NamedImprover("2-opt");improver.improve(&showcase,&mut improved);all_candidates.push(RouteResult{name:format!("{name} + {}",improver.name()),metrics:metrics(&showcase,&improved),route:improved,compute_ms:t.elapsed().as_secs_f64()*1000.0});
        r.clear();
    }
    all_candidates.push(anneal_result);
    let final_result=all_candidates.into_iter().min_by(|a,b|a.metrics.distance_km.total_cmp(&b.metrics.distance_km)).unwrap();
    let detour=drone::visibility_detour((-122.33,47.61),(-71.06,42.36),&drone::US_ZONES);

    write_route_csv(&out_dir.join("santa_route.csv"),&showcase,&final_result)?;
    write_rankings(&out_dir.join("route_rankings.csv"),&showcase,&builder_results)?;
    write_benchmarks(&out_dir.join("instance_results.csv"),&bench_runs)?;
    write_search(&out_dir.join("weighted_astar.csv"),&search_results)?;
    write_python(&out_dir.join("python_rust_speed.csv"),&py_results)?;

    let python_ms:HashMap<String,f64>=py_results.iter().map(|p|(p.algorithm.clone(),p.elapsed_ms)).collect();
    plots::generate(&figure_dir,&map,&cities,&showcase,&builder_results,&bench_runs,&anneal_trace,&aco_problem,&pheromone,&search_results,&detour,&drone_result,&python_ms,&final_result)?;
    write_summary(&out_dir.join("run_summary.md"),&builder_results,&bench_runs,&search_results,&final_result,&drone_result,&py_results);
    println!("Showcase lower bound: {:.0} km; final route {:.0} km (+{:.1}% over MST bound), {:.1} h mission, {:.1} h population-weighted wait.",mst_lower_bound(&showcase),final_result.metrics.distance_km,100.0*(final_result.metrics.distance_km/mst_lower_bound(&showcase)-1.0),final_result.metrics.mission_hours,final_result.metrics.weighted_wait_hours);
    println!("Drone Q-learning last-100 success: {:.0}%; {} benchmark rows; {} weighted-A* records.",100.0*drone_result.success_last_100,bench_runs.len(),search_results.len());
    println!("Wrote 14 linear-scale figures in {} and CSV/Markdown outputs in {}.",figure_dir.display(),out_dir.display());
    Ok(())
}

fn arg_path(args:&[String],key:&str,default:&str)->PathBuf{args.windows(2).find(|w|w[0]==key).map(|w|PathBuf::from(&w[1])).unwrap_or_else(||PathBuf::from(default))}

fn benchmark_matrix(cities:&[City])->Result<Vec<BenchRun>,Box<dyn Error>>{
    let instances=model::random_problem_seeds(cities.len(),25,30,SEED^0xB3AC);
    let pool=rayon::ThreadPoolBuilder::new().num_threads(2).build()?;
    let runs=pool.install(||instances.par_iter().enumerate().map(|(instance,ids)|{
        let p=make_problem(cities,ids).expect("sampled city indices are valid");let lower=mst_lower_bound(&p).max(1.0);
        let mut out=Vec::new();
        for builder in BUILDERS{
            let b=NamedBuilder(builder);let t=Instant::now();let initial=b.build(&p,SEED^(instance as u64*101+builder.len() as u64));let build_ms=t.elapsed().as_secs_f64()*1000.0;
            let m=metrics(&p,&initial);out.push(BenchRun{instance:instance+1,builder:b.name().to_string(),improver:"None".into(),distance_km:m.distance_km,mission_hours:m.mission_hours,weighted_wait_hours:m.weighted_wait_hours,gap_pct:100.0*(m.distance_km/lower-1.0),compute_ms:build_ms});
            for improver in ["2-opt","Or-opt"]{let mut route=initial.clone();let ti=Instant::now();let imp=NamedImprover(improver);imp.improve(&p,&mut route);let ms=build_ms+ti.elapsed().as_secs_f64()*1000.0;let m=metrics(&p,&route);out.push(BenchRun{instance:instance+1,builder:b.name().to_string(),improver:imp.name().into(),distance_km:m.distance_km,mission_hours:m.mission_hours,weighted_wait_hours:m.weighted_wait_hours,gap_pct:100.0*(m.distance_km/lower-1.0),compute_ms:ms});}
        }
        let mut route=greedy_nearest(&p,&(0..p.cities.len()).collect::<Vec<_>>());let t=Instant::now();let (best,_)=anneal(&p,&route,SEED+instance as u64,2500);let ms=t.elapsed().as_secs_f64()*1000.0;route.clear();let m=metrics(&p,&best);out.push(BenchRun{instance:instance+1,builder:"Annealing".into(),improver:"2-opt seed".into(),distance_km:m.distance_km,mission_hours:m.mission_hours,weighted_wait_hours:m.weighted_wait_hours,gap_pct:100.0*(m.distance_km/lower-1.0),compute_ms:ms});out
    }).flatten().collect::<Vec<_>>());
    Ok(runs)
}

#[derive(Clone,Debug)]
pub struct SearchPoint{pub instance:usize,pub epsilon:f64,pub gap_pct:f64,pub expanded:usize,pub exact_km:f64,pub found_km:f64}
fn search_experiments(cities:&[City])->Result<Vec<SearchPoint>,Box<dyn Error>>{
    let samples=model::random_problem_seeds(cities.len(),12,8,SEED^0xA57A);let mut rows=Vec::new();
    for (i,ids) in samples.iter().enumerate(){let p=make_problem(cities,ids)?;let exact=search::held_karp(&p);
        for epsilon in [1.0,1.2,1.5,2.0,3.0]{let r=search::weighted_a_star(&p,epsilon);if r.route.len()!=12||(route_distance(&p,&r.route)-r.distance_km).abs()>1e-5{return Err("weighted A* returned an invalid tour".into());}if epsilon==1.0&&r.distance_km>exact.distance_km+1e-5{return Err("A* with epsilon 1 exceeded the exact reference".into());}rows.push(SearchPoint{instance:i+1,epsilon,gap_pct:search::route_gap_percent(r.distance_km,exact.distance_km),expanded:r.expanded,exact_km:exact.distance_km,found_km:r.distance_km});}
    }
    Ok(rows)
}

fn python_benchmark(cities_path:&PathBuf,cities:&[City])->Result<Vec<PyResult>,Box<dyn Error>>{
    let p=make_problem(cities,&(0..30).collect::<Vec<_>>())?;let repeat=12usize;let mut rust=Vec::new();
    for (name,func) in [("Nearest neighbor",0), ("2-opt",1)]{let start=Instant::now();let mut final_route=Vec::new();for _ in 0..repeat{let pp=std::hint::black_box(&p);let mut route=build_route("Nearest neighbor",pp,SEED);if func==1{improve_route("2-opt",pp,&mut route);}std::hint::black_box(route_checksum(&route));final_route=route;}rust.push((name.to_string(),start.elapsed().as_secs_f64()*1000.0/repeat as f64,route_checksum(&final_route),route_distance(&p,&final_route)));}
    let py_path=PathBuf::from("tools/python_bench.py");let result=Command::new("python").arg(py_path).arg(cities_path).output();
    let Ok(output)=result else{return Ok(rust.into_iter().map(|(algorithm,elapsed_ms,checksum,distance_km)|PyResult{algorithm:format!("{algorithm} (Rust; Python unavailable)"),elapsed_ms,checksum,distance_km}).collect());};
    if !output.status.success(){return Ok(rust.into_iter().map(|(algorithm,elapsed_ms,checksum,distance_km)|PyResult{algorithm:format!("{algorithm} (Rust; Python unavailable)"),elapsed_ms,checksum,distance_km}).collect());}
    let py:PyBench=serde_json::from_slice(&output.stdout)?;let mut results=Vec::new();
    for (algorithm,rms,checksum,distance_km) in rust{let p=py.results.iter().find(|p|p.algorithm==algorithm).ok_or("Python benchmark output missing algorithm")?;if p.checksum!=checksum|| (p.distance_km-distance_km).abs()>1e-5{return Err(format!("Rust/Python route checksum mismatch for {algorithm}: {} vs {checksum}",p.checksum).into());}
        results.push(PyResult{algorithm:format!("{algorithm} — Rust"),elapsed_ms:rms,checksum,distance_km});results.push(PyResult{algorithm:format!("{algorithm} — Python"),elapsed_ms:p.elapsed_ms,checksum:p.checksum,distance_km:p.distance_km});}
    Ok(results)
}

fn route_checksum(route:&[usize])->i64{route.iter().enumerate().map(|(i,&c)|(i as i64+1)*(c as i64+1)).sum()}

fn write_route_csv(path:&PathBuf,p:&Problem,r:&RouteResult)->Result<(),Box<dyn Error>>{
    let mut w=csv::Writer::from_path(path)?;w.write_record(["sequence","waypoint","country","latitude","longitude","population_estimate","leg_distance_km","ground_speed_kmh","heading_degrees","arrival_hours_after_departure","dwell_hours"])?;
    w.write_record(["0","North Pole","",&format!("{:.5}",DEPOT.1),&format!("{:.5}",DEPOT.0),"0","0.0",&format!("{CRUISE_KMH:.0}"),"","0.000","0.000"])?;
    let mut elapsed=0.0;let mut prev=DEPOT;
    for (i,&idx) in r.route.iter().enumerate(){let c=&p.cities[idx];let pos=(c.longitude,c.latitude);let leg=model::haversine_km(prev,pos);elapsed+=leg/CRUISE_KMH;let dwell=model::dwell_hours(c.population_estimate);let heading=bearing(prev,pos);w.write_record([(i+1).to_string(),c.name.clone(),c.country.clone(),format!("{:.5}",c.latitude),format!("{:.5}",c.longitude),c.population_estimate.to_string(),format!("{leg:.2}"),format!("{CRUISE_KMH:.0}"),format!("{heading:.1}"),format!("{elapsed:.4}"),format!("{dwell:.3}")])?;elapsed+=dwell;prev=pos;}
    let leg=model::haversine_km(prev,DEPOT);elapsed+=leg/CRUISE_KMH;w.write_record([(r.route.len()+1).to_string(),"North Pole (home)".into(),String::new(),format!("{:.5}",DEPOT.1),format!("{:.5}",DEPOT.0),"0".into(),format!("{leg:.2}"),format!("{CRUISE_KMH:.0}"),format!("{:.1}",bearing(prev,DEPOT)),format!("{elapsed:.4}"),"0.000".into()])?;w.flush()?;Ok(())
}
fn bearing(a:(f64,f64),b:(f64,f64))->f64{let (p1,p2)=(a.1.to_radians(),b.1.to_radians());let dl=(b.0-a.0).to_radians();let y=dl.sin()*p2.cos();let x=p1.cos()*p2.sin()-p1.sin()*p2.cos()*dl.cos();y.atan2(x).to_degrees().rem_euclid(360.0)}

fn write_rankings(path:&PathBuf,p:&Problem,rows:&[RouteResult])->Result<(),Box<dyn Error>>{let mut w=csv::Writer::from_path(path)?;w.write_record(["builder","distance_km","flight_hours","mission_hours","population_weighted_wait_hours","compute_ms","mst_gap_percent"])?;let lower=mst_lower_bound(p);for r in rows{let m=r.metrics;w.write_record([r.name.clone(),format!("{:.2}",m.distance_km),format!("{:.3}",m.flight_hours),format!("{:.3}",m.mission_hours),format!("{:.3}",m.weighted_wait_hours),format!("{:.3}",r.compute_ms),format!("{:.2}",100.0*(m.distance_km/lower-1.0))])?;}w.flush()?;Ok(())}
fn write_benchmarks(path:&PathBuf,rows:&[BenchRun])->Result<(),Box<dyn Error>>{let mut w=csv::Writer::from_path(path)?;w.write_record(["instance","builder","improver","distance_km","mission_hours","weighted_wait_hours","mst_gap_percent","compute_ms"])?;for r in rows{w.write_record([r.instance.to_string(),r.builder.clone(),r.improver.clone(),format!("{:.3}",r.distance_km),format!("{:.4}",r.mission_hours),format!("{:.4}",r.weighted_wait_hours),format!("{:.3}",r.gap_pct),format!("{:.4}",r.compute_ms)])?;}w.flush()?;Ok(())}
fn write_search(path:&PathBuf,rows:&[SearchPoint])->Result<(),Box<dyn Error>>{let mut w=csv::Writer::from_path(path)?;w.write_record(["instance","epsilon","gap_percent","nodes_expanded","exact_km","found_km"])?;for r in rows{w.write_record([r.instance.to_string(),format!("{:.2}",r.epsilon),format!("{:.5}",r.gap_pct),r.expanded.to_string(),format!("{:.3}",r.exact_km),format!("{:.3}",r.found_km)])?;}w.flush()?;Ok(())}
fn write_python(path:&PathBuf,rows:&[PyResult])->Result<(),Box<dyn Error>>{let mut w=csv::Writer::from_path(path)?;w.write_record(["algorithm","elapsed_ms_per_run","route_checksum","distance_km"])?;for r in rows{w.write_record([r.algorithm.clone(),format!("{:.6}",r.elapsed_ms),r.checksum.to_string(),format!("{:.6}",r.distance_km)])?;}w.flush()?;Ok(())}

fn write_summary(path:&PathBuf,builders:&[RouteResult],runs:&[BenchRun],searches:&[SearchPoint],route:&RouteResult,drone:&drone::DroneResult,py:&[PyResult]){
    let mut s=String::from("# Santa's Route run summary\n\nReal city coordinates and public-domain Natural Earth boundaries; 100 cities across the showcase map. Great-circle distance, constant 850 km/h speed, zero wind, and population-scaled dwell are used.\n\n## Showcase rankings\n\n| Builder | Distance km | Mission h | Weighted wait h | Compute ms |\n|---|---:|---:|---:|---:|\n");
    let mut ranked=builders.to_vec();ranked.sort_by(|a,b|a.metrics.distance_km.total_cmp(&b.metrics.distance_km));for r in ranked{s.push_str(&format!("| {} | {:.0} | {:.1} | {:.1} | {:.2} |\n",r.name,r.metrics.distance_km,r.metrics.mission_hours,r.metrics.weighted_wait_hours,r.compute_ms));}
    s.push_str(&format!("\n## Final route\n\n**{}**: {:.0} km, {:.1} flight hours, {:.1} mission hours, {:.1} population-weighted wait hours. See `out/santa_route.csv`.\n",route.name,route.metrics.distance_km,route.metrics.flight_hours,route.metrics.mission_hours,route.metrics.weighted_wait_hours));
    s.push_str(&format!("\n## Experiments\n\n- Builder/improver benchmark rows: {} across 30 deterministic instances.\n- Weighted-A* samples: {}; exact Held–Karp reference computed for each 12-city case.\n- Q-learning drone demo: {:.0}% success over the final 100 training episodes.\n- Python comparison rows: {}; route checksums match wherever Python is available.\n- All timing axes use ordinary linear scales; no wind model is included.\n",runs.len(),searches.len(),100.0*drone.success_last_100,py.len()));
    let _=fs::write(path,s);
}
