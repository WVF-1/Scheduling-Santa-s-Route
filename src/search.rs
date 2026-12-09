use crate::model::Problem;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

#[derive(Clone, Debug)]
pub struct SearchResult { pub route: Vec<usize>, pub distance_km: f64, pub expanded: usize }

pub fn held_karp(p:&Problem)->SearchResult{
    let n=p.cities.len(); assert!(n<=20,"Held-Karp reference is limited to 20 cities");
    let states=1usize<<n;let mut dp=vec![f64::INFINITY;states*n];let mut parent=vec![usize::MAX;states*n];
    for j in 0..n {let mask=1usize<<j;dp[mask*n+j]=p.distances[0][j+1];}
    let mut expanded=0;
    for mask in 1..states {for last in 0..n {let cur=dp[mask*n+last];if !cur.is_finite(){continue;}expanded+=1;
        let remaining=(!mask)&(states-1);let mut bits=remaining;
        while bits!=0{let next=bits.trailing_zeros() as usize;bits&=bits-1;let m2=mask|(1<<next);let i=m2*n+next;let cost=cur+p.distances[last+1][next+1];if cost<dp[i]{dp[i]=cost;parent[i]=last;}}
    }}
    let full=states-1;
    let (end,cost)=(0..n).map(|j|(j,dp[full*n+j]+p.distances[j+1][0])).min_by(|a,b|a.1.total_cmp(&b.1)).unwrap();
    let mut last=end;let mut mask=full;let mut route=Vec::with_capacity(n);
    loop{route.push(last);let prev=parent[mask*n+last];mask^=1<<last;if prev==usize::MAX{break;}last=prev;}
    route.reverse();
    SearchResult{route,distance_km:cost,expanded}
}

#[derive(Clone,Copy,Debug)]
struct Node{f:f64,g:f64,mask:u32,last:usize}
impl PartialEq for Node{fn eq(&self,o:&Self)->bool{self.f==o.f&&self.g==o.g&&self.mask==o.mask&&self.last==o.last}}
impl Eq for Node{}
impl PartialOrd for Node{fn partial_cmp(&self,o:&Self)->Option<Ordering>{Some(self.cmp(o))}}
impl Ord for Node{fn cmp(&self,o:&Self)->Ordering{o.f.total_cmp(&self.f).then_with(||o.g.total_cmp(&self.g)).then_with(||o.last.cmp(&self.last))}}

pub fn weighted_a_star(p:&Problem,epsilon:f64)->SearchResult{
    let n=p.cities.len();assert!(n<=20,"A* implementation is limited to 20 cities");
    let states=1usize<<n;let full=(states-1) as u32;
    let mut best=vec![f64::INFINITY;states*n];let mut parent=vec![usize::MAX;states*n];let mut heap=BinaryHeap::new();
    for j in 0..n{let mask=1usize<<j;let g=p.distances[0][j+1];best[mask*n+j]=g;heap.push(Node{g,f:g+epsilon*heuristic(p,mask as u32,j),mask:mask as u32,last:j});}
    let mut expanded=0;
    while let Some(cur)=heap.pop(){let i=cur.mask as usize*n+cur.last;if cur.g>best[i]+1e-8{continue;}expanded+=1;
        if cur.mask==full{
            let mut route=Vec::with_capacity(n);let mut mask=full as usize;let mut last=cur.last;
            loop{route.push(last);let prev=parent[mask*n+last];mask^=1<<last;if prev==usize::MAX{break;}last=prev;}
            route.reverse();return SearchResult{distance_km:cur.g+p.distances[cur.last+1][0],route,expanded};
        }
        let remaining=full & !cur.mask;let mut bits=remaining;
        while bits!=0{let j=bits.trailing_zeros() as usize;bits&=bits-1;let mask=cur.mask|(1<<j);let g=cur.g+p.distances[cur.last+1][j+1];let ni=mask as usize*n+j;
            if g+1e-8<best[ni]{best[ni]=g;parent[ni]=cur.last;heap.push(Node{g,f:g+epsilon*heuristic(p,mask,j),mask,last:j});}
        }
    }
    unreachable!("complete route state graph is connected")
}

fn heuristic(p:&Problem,mask:u32,last:usize)->f64{
    let n=p.cities.len();let unvisited:Vec<usize>=(0..n).filter(|&i|mask&(1<<i)==0).map(|i|i+1).collect();
    if unvisited.is_empty(){return p.distances[last+1][0];}
    let current=last+1;let from_current=unvisited.iter().map(|&i|p.distances[current][i]).fold(f64::INFINITY,f64::min);
    let to_depot=unvisited.iter().map(|&i|p.distances[0][i]).fold(f64::INFINITY,f64::min);
    let mut selected=vec![false;unvisited.len()];let mut best=vec![f64::INFINITY;unvisited.len()];best[0]=0.0;let mut mst=0.0;
    for _ in 0..unvisited.len(){let k=(0..unvisited.len()).filter(|&i|!selected[i]).min_by(|&a,&b|best[a].total_cmp(&best[b])).unwrap();selected[k]=true;mst+=best[k];for j in 0..unvisited.len(){if !selected[j]{let d=p.distances[unvisited[k]][unvisited[j]];if d<best[j]{best[j]=d;}}}}
    from_current+mst+to_depot
}

pub fn route_gap_percent(distance:f64,optimum:f64)->f64{100.0*(distance/optimum.max(1e-9)-1.0)}
