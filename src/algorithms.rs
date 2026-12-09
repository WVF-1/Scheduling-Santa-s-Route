use crate::model::{greedy_nearest, route_distance, Problem};
use rand::{rngs::StdRng, seq::SliceRandom, Rng, SeedableRng};
use std::f64::consts::PI;

pub const BUILDERS: [&str; 11] = [
    "Random", "Population ↓", "Population ↑", "North–South", "East–West",
    "Snake sweep", "Straight-line", "Least turns", "Nearest neighbor", "Cheapest insertion", "Hilbert curve",
];
pub const IMPROVERS: [&str; 3] = ["None", "2-opt", "Or-opt"];

pub trait TourBuilder: Sync {
    fn name(&self) -> &'static str;
    fn build(&self, p: &Problem, seed: u64) -> Vec<usize>;
}
pub trait TourImprover: Sync {
    fn name(&self) -> &'static str;
    fn improve(&self, p: &Problem, route: &mut Vec<usize>);
}
pub struct NamedBuilder(pub &'static str);
impl TourBuilder for NamedBuilder{
    fn name(&self)->&'static str{self.0}
    fn build(&self,p:&Problem,seed:u64)->Vec<usize>{build_route(self.0,p,seed)}
}
pub struct NamedImprover(pub &'static str);
impl TourImprover for NamedImprover{
    fn name(&self)->&'static str{self.0}
    fn improve(&self,p:&Problem,route:&mut Vec<usize>){improve_route(self.0,p,route)}
}

pub fn build_route(name: &str, p: &Problem, seed: u64) -> Vec<usize> {
    let mut ids: Vec<usize> = (0..p.cities.len()).collect();
    match name {
        "Random" => ids.shuffle(&mut StdRng::seed_from_u64(seed)),
        "Population ↓" => ids.sort_by_key(|&i| std::cmp::Reverse(p.cities[i].population_estimate)),
        "Population ↑" => ids.sort_by_key(|&i| p.cities[i].population_estimate),
        "North–South" => ids.sort_by(|&a,&b| p.cities[b].latitude.total_cmp(&p.cities[a].latitude)),
        "East–West" => ids.sort_by(|&a,&b| p.cities[a].longitude.total_cmp(&p.cities[b].longitude)),
        "Snake sweep" => {
            ids.sort_by(|&a,&b| {
                let band_a=(p.cities[a].latitude/12.0).floor() as i32;
                let band_b=(p.cities[b].latitude/12.0).floor() as i32;
                band_b.cmp(&band_a).then_with(|| {
                    if band_a.rem_euclid(2)==0 { p.cities[a].longitude.total_cmp(&p.cities[b].longitude) }
                    else { p.cities[b].longitude.total_cmp(&p.cities[a].longitude) }
                })
            });
        }
        "Straight-line" => ids=heading_greedy(p, 0.45),
        "Least turns" => ids=heading_greedy(p, 2.5),
        "Nearest neighbor" => ids=greedy_nearest(p,&ids),
        "Cheapest insertion" => ids=cheapest_insertion(p,&ids),
        "Hilbert curve" => {
            ids.sort_by_key(|&i| {
                let x=(((p.cities[i].longitude+180.0)/360.0)*65535.0).clamp(0.0,65535.0) as u32;
                let y=(((p.cities[i].latitude+60.0)/145.0)*65535.0).clamp(0.0,65535.0) as u32;
                hilbert_index(16,x,y)
            });
        }
        _ => ids=greedy_nearest(p,&ids),
    }
    ids
}

pub fn improve_route(name: &str, p: &Problem, route: &mut Vec<usize>) {
    match name {
        "2-opt" => two_opt(p,route),
        "Or-opt" => or_opt(p,route),
        _ => {}
    }
}

pub fn two_opt(p: &Problem, route: &mut Vec<usize>) {
    if route.len()<4 { return; }
    loop {
        let mut changed=false;
        'scan: for i in 0..route.len()-1 {
            for j in i+2..route.len() {
                let before_a=if i==0 {0} else {route[i-1]+1};
                let before_b=route[i]+1;
                let before_c=route[j]+1;
                let before_d=if j+1==route.len(){0}else{route[j+1]+1};
                let old=p.distances[before_a][before_b]+p.distances[before_c][before_d];
                let new=p.distances[before_a][before_c]+p.distances[before_b][before_d];
                if new+1e-8<old { route[i..=j].reverse(); changed=true; break 'scan; }
            }
        }
        if !changed { break; }
    }
}

pub fn or_opt(p: &Problem, route: &mut Vec<usize>) {
    if route.len()<5 { return; }
    for _ in 0..2 {
        let mut changed=false;
        'scan: for len in 1..=3.min(route.len()-2) {
            for from in 0..=route.len()-len {
                let chunk=route[from..from+len].to_vec();
                let mut reduced=route.clone(); reduced.drain(from..from+len);
                for to in 0..=reduced.len() {
                    let mut candidate=reduced.clone(); candidate.splice(to..to,chunk.iter().copied());
                    if route_distance(p,&candidate)+1e-7<route_distance(p,route) { *route=candidate; changed=true; break 'scan; }
                }
            }
        }
        if !changed {break;}
    }
}

pub fn anneal(p:&Problem, route:&[usize], seed:u64, iterations:usize)->(Vec<usize>,Vec<(usize,f64)>) {
    let mut rng=StdRng::seed_from_u64(seed);
    let mut current=route.to_vec();
    if current.len()<4 { return (current,Vec::new()); }
    let mut best=current.clone();
    let mut cost=route_distance(p,&current); let mut best_cost=cost;
    let mut trace=Vec::new();
    let start_temp=(cost/current.len() as f64*0.22).max(100.0);
    let end_temp=1.0;
    for step in 0..iterations {
        let i=rng.gen_range(0..current.len()-1); let j=rng.gen_range(i+1..current.len());
        current[i..=j].reverse();
        let next=route_distance(p,&current); let t=step as f64/(iterations.max(1) as f64);
        let temp=start_temp*(end_temp/start_temp).powf(t);
        if next<cost || rng.gen::<f64>()<((cost-next)/temp).exp().min(1.0) { cost=next; if cost<best_cost {best_cost=cost;best=current.clone();} }
        else {current[i..=j].reverse();}
        if step%100==0 || step+1==iterations {trace.push((step+1,best_cost));}
    }
    (best,trace)
}

pub fn ant_colony(p:&Problem, seed:u64, generations:usize, ants:usize)->(Vec<usize>,Vec<Vec<Vec<f64>>>) {
    let n=p.cities.len(); let mut rng=StdRng::seed_from_u64(seed);
    let mut pheromone:Vec<Vec<f64>>=vec![vec![1.0;n+1];n+1];
    let mut best=Vec::new(); let mut best_cost=f64::INFINITY; let mut snapshots=Vec::new();
    for gen in 0..generations {
        let mut tours=Vec::with_capacity(ants);
        for _ in 0..ants {
            let mut route=Vec::with_capacity(n); let mut todo:Vec<usize>=(0..n).collect(); let mut current=0usize;
            while !todo.is_empty() {
                let weights:Vec<f64>=todo.iter().map(|&c|{
                    let d=p.distances[current][c+1].max(1.0);
                    pheromone[current][c+1].powf(1.0)*(1.0/d).powf(2.0)
                }).collect();
                let total: f64=weights.iter().sum(); let mut draw=rng.gen::<f64>()*total; let mut chosen=todo.len()-1;
                for (i,w) in weights.iter().enumerate(){draw-=w;if draw<=0.0{chosen=i;break;}}
                let next=todo.remove(chosen);route.push(next);current=next+1;
            }
            let cost=route_distance(p,&route); if cost<best_cost {best_cost=cost;best=route.clone();}
            tours.push((route,cost));
        }
        for row in &mut pheromone { for x in row { *x*=0.82; } }
        for (route,cost) in tours {
            let mut prev=0;
            for &city in &route {let next=city+1;let deposit=12000.0/cost.max(1.0);pheromone[prev][next]+=deposit;pheromone[next][prev]+=deposit;prev=next;}
            let deposit=12000.0/cost.max(1.0);pheromone[prev][0]+=deposit;pheromone[0][prev]+=deposit;
        }
        if gen==0 || gen+1==generations/2 || gen+1==generations {snapshots.push(pheromone.clone());}
    }
    (best,snapshots)
}

pub fn heading_greedy(p:&Problem, penalty:f64)->Vec<usize> {
    let mut remaining:Vec<usize>=(0..p.cities.len()).collect();
    let (pos,&first)=remaining.iter().enumerate().min_by(|(_,a),(_,b)|p.distances[0][**a+1].total_cmp(&p.distances[0][**b+1])).unwrap();
    remaining.remove(pos);let mut route=vec![first];let mut current=first+1;let mut previous_coord=(0.0,89.5);
    while !remaining.is_empty(){
        let here=(p.cities[current-1].longitude,p.cities[current-1].latitude);
        let score=|&candidate:&usize|{
            let there=(p.cities[candidate].longitude,p.cities[candidate].latitude);
            let d=p.distances[current][candidate+1];
            let v1=((here.0-previous_coord.0)*here.1.to_radians().cos(),here.1-previous_coord.1);
            let v2=((there.0-here.0)*here.1.to_radians().cos(),there.1-here.1);
            let denom=(v1.0.powi(2)+v1.1.powi(2)).sqrt()*(v2.0.powi(2)+v2.1.powi(2)).sqrt();
            let angle=if denom<1e-9 {0.0}else{((v1.0*v2.0+v1.1*v2.1)/denom).clamp(-1.0,1.0).acos()};
            d*(1.0+penalty*angle/PI)
        };
        let (pos,&next)=remaining.iter().enumerate().min_by(|(_,a),(_,b)|score(a).total_cmp(&score(b))).unwrap();
        previous_coord=here;remaining.remove(pos);route.push(next);current=next+1;
    }
    route
}

pub fn cheapest_insertion(p:&Problem, remaining:&[usize])->Vec<usize>{
    if remaining.len()<2{return remaining.to_vec();}
    let mut todo=remaining.to_vec();
    let (pos,&first)=todo.iter().enumerate().min_by(|(_,a),(_,b)|p.distances[0][**a+1].total_cmp(&p.distances[0][**b+1])).unwrap();todo.remove(pos);
    let (pos,&second)=todo.iter().enumerate().min_by(|(_,a),(_,b)|p.distances[first+1][**a+1].total_cmp(&p.distances[first+1][**b+1])).unwrap();todo.remove(pos);
    let mut route=vec![first,second];
    while !todo.is_empty(){
        let mut best=(f64::INFINITY,0usize,0usize);
        for (ci,&c) in todo.iter().enumerate(){for at in 0..route.len(){
            let left=if at==0{0}else{route[at-1]+1};let mid=route[at]+1;let right=c+1;
            let delta=p.distances[left][right]+p.distances[right][mid]-p.distances[left][mid];
            if delta<best.0{best=(delta,ci,at);}
        }}
        let c=todo.remove(best.1);route.insert(best.2,c);
    }
    route
}

fn hilbert_index(bits:u32,mut x:u32,mut y:u32)->u64{
    let mut d=0u64;let mut s=1u32<<(bits-1);
    while s>0{let rx=if x&s>0{1}else{0};let ry=if y&s>0{1}else{0};d+=(s as u64*s as u64)*((3*rx)^ry) as u64;
        if ry==0{if rx==1{let n=(1u32<<bits)-1;x=n-x;y=n-y;}std::mem::swap(&mut x,&mut y);}s>>=1;}
    d
}
