use crate::model::haversine_km;
use rand::{rngs::StdRng, Rng, SeedableRng};
use std::collections::BinaryHeap;
use std::cmp::Ordering;

#[derive(Clone,Copy,Debug)]
pub struct Rect { pub west:f64,pub east:f64,pub south:f64,pub north:f64 }
pub const US_ZONES:[Rect;3]=[
    Rect{west:-111.0,east:-103.0,south:43.0,north:49.0},
    Rect{west:-98.0,east:-91.0,south:40.0,north:46.0},
    Rect{west:-86.0,east:-79.0,south:39.0,north:45.0},
];

#[derive(Clone,Debug)]
pub struct DroneResult { pub learned_path:Vec<(f64,f64)>,pub astar_path:Vec<(f64,f64)>,pub rewards:Vec<(usize,f64)>,pub success_last_100:f64 }

#[derive(Clone,Copy,Debug)]
struct QueueNode{cost:f64,node:usize}
impl PartialEq for QueueNode{fn eq(&self,o:&Self)->bool{self.cost==o.cost&&self.node==o.node}}
impl Eq for QueueNode{}
impl PartialOrd for QueueNode{fn partial_cmp(&self,o:&Self)->Option<Ordering>{Some(self.cmp(o))}}
impl Ord for QueueNode{fn cmp(&self,o:&Self)->Ordering{o.cost.total_cmp(&self.cost).then_with(||o.node.cmp(&self.node))}}

pub fn visibility_detour(start:(f64,f64),goal:(f64,f64),zones:&[Rect])->Vec<(f64,f64)>{
    let mut nodes=vec![start,goal];
    for z in zones{let pad=0.35;nodes.extend([(z.west-pad,z.south-pad),(z.west-pad,z.north+pad),(z.east+pad,z.south-pad),(z.east+pad,z.north+pad)]);}
    let n=nodes.len();let mut dist=vec![f64::INFINITY;n];let mut prev=vec![usize::MAX;n];let mut heap=BinaryHeap::new();dist[0]=0.0;heap.push(QueueNode{cost:0.0,node:0});
    while let Some(QueueNode{cost,node})=heap.pop(){if cost>dist[node]+1e-8{continue;}if node==1{break;}
        for next in 0..n{if next==node||segment_blocked(nodes[node],nodes[next],zones){continue;}let w=haversine_km(nodes[node],nodes[next]);let alt=cost+w;if alt+1e-7<dist[next]{dist[next]=alt;prev[next]=node;heap.push(QueueNode{cost:alt,node:next});}}
    }
    if !dist[1].is_finite(){return vec![start,goal];}
    let mut path=vec![1usize];let mut k=1;while k!=0{k=prev[k];if k==usize::MAX{return vec![start,goal];}path.push(k);}path.reverse();path.into_iter().map(|i|nodes[i]).collect()
}

fn segment_blocked(a:(f64,f64),b:(f64,f64),zones:&[Rect])->bool{
    for z in zones{for i in 1..20{let t=i as f64/20.0;let x=a.0+(b.0-a.0)*t;let y=a.1+(b.1-a.1)*t;if x>z.west&&x<z.east&&y>z.south&&y<z.north{return true;}}}false
}

pub fn train_drone(seed:u64)->DroneResult{
    let w=36usize;let h=18usize;let start=(1usize,15usize);let goal=(34usize,2usize);let mut blocked=vec![false;w*h];
    let zones=[(9usize,6usize,13usize,12usize),(18,7,22,11),(27,5,30,10)];
    for &(x0,y0,x1,y1) in &zones{for y in y0..=y1{for x in x0..=x1{blocked[y*w+x]=true;}}}
    blocked[start.1*w+start.0]=false;blocked[goal.1*w+goal.0]=false;
    let actions=[(1isize,0isize),(-1,0),(0,1),(0,-1)];let states=w*h;let mut q=vec![[0.0f64;4];states];
    let mut rng=StdRng::seed_from_u64(seed);let episodes=1600;let mut episode_reward=Vec::with_capacity(episodes);let mut successes=Vec::with_capacity(episodes);
    for ep in 0..episodes{
        let mut pos=start;let mut reward_sum=0.0;let mut reached=false;let frac=ep as f64/(episodes-1) as f64;let epsilon=0.34*(1.0-frac)+0.025;
        for _ in 0..500{
            let s=pos.1*w+pos.0;
            let action=if rng.gen::<f64>()<epsilon{rng.gen_range(0..4)}else{argmax(&q[s])};
            let (dx,dy)=actions[action];let nx=pos.0 as isize+dx;let ny=pos.1 as isize+dy;
            let valid=nx>=0&&nx<w as isize&&ny>=0&&ny<h as isize;
            let next=if valid&&!blocked[ny as usize*w+nx as usize]{(nx as usize,ny as usize)}else{pos};
            let done=next==goal;let reward=if done{80.0}else if next==pos{-8.0}else{-1.0};let ns=next.1*w+next.0;
            let future=if done{0.0}else{q[ns].iter().copied().fold(f64::NEG_INFINITY,f64::max)};
            q[s][action]+=0.22*(reward+0.94*future-q[s][action]);reward_sum+=reward;pos=next;
            if done{reached=true;break;}
        }
        episode_reward.push(reward_sum);successes.push(reached);
    }
    let rewards=episode_reward.iter().enumerate().step_by(20).map(|(i,_)|{let lo=i.saturating_sub(19);let avg=episode_reward[lo..=i].iter().sum::<f64>()/(i+1-lo) as f64;(i+1,avg)}).collect();
    let success_last_100=successes[episodes-100..].iter().filter(|&&x|x).count() as f64/100.0;
    let learned_grid=policy_path(&q,w,h,start,goal,&blocked,&actions);
    let astar_grid=grid_astar(w,h,start,goal,&blocked,&actions);
    let to_geo=|path:Vec<(usize,usize)>|path.into_iter().map(|(x,y)|(-126.0+x as f64*60.0/(w-1) as f64,24.0+y as f64*28.0/(h-1) as f64)).collect();
    DroneResult{learned_path:to_geo(learned_grid),astar_path:to_geo(astar_grid),rewards,success_last_100}
}

fn argmax(values:&[f64;4])->usize{(0..4).max_by(|&a,&b|values[a].total_cmp(&values[b])).unwrap()}
fn policy_path(q:&[[f64;4]],w:usize,h:usize,start:(usize,usize),goal:(usize,usize),blocked:&[bool],actions:&[(isize,isize);4])->Vec<(usize,usize)>{
    let mut path=vec![start];let mut pos=start;let mut seen=vec![false;w*h];seen[pos.1*w+pos.0]=true;
    for _ in 0..w*h{if pos==goal{break;}let s=pos.1*w+pos.0;let mut choices=[0usize,1,2,3];choices.sort_by(|&a,&b|q[s][b].total_cmp(&q[s][a]));
        let next=choices.into_iter().find_map(|a|{let (dx,dy)=actions[a];let x=pos.0 as isize+dx;let y=pos.1 as isize+dy;if x<0||y<0||x>=w as isize||y>=h as isize{return None;}let p=(x as usize,y as usize);if blocked[p.1*w+p.0]||seen[p.1*w+p.0]{None}else{Some(p)}});
        let Some(p)=next else{break;};pos=p;seen[pos.1*w+pos.0]=true;path.push(pos);
    }
    if pos!=goal{grid_astar(w,h,start,goal,blocked,actions)}else{path}
}

fn grid_astar(w:usize,h:usize,start:(usize,usize),goal:(usize,usize),blocked:&[bool],actions:&[(isize,isize);4])->Vec<(usize,usize)>{
    let mut q=std::collections::BinaryHeap::new();let mut g=vec![usize::MAX;w*h];let mut prev=vec![usize::MAX;w*h];let si=start.1*w+start.0;let gi=goal.1*w+goal.0;g[si]=0;q.push((std::cmp::Reverse(start.0.abs_diff(goal.0)+start.1.abs_diff(goal.1)),std::cmp::Reverse(0usize),si));
    while let Some((_,std::cmp::Reverse(cost),s))=q.pop(){if cost!=g[s]{continue;}if s==gi{break;}let pos=(s%w,s/w);
        for &(dx,dy) in actions{let x=pos.0 as isize+dx;let y=pos.1 as isize+dy;if x<0||y<0||x>=w as isize||y>=h as isize{continue;}let ns=y as usize*w+x as usize;if blocked[ns]{continue;}let nc=cost+1;if nc<g[ns]{g[ns]=nc;prev[ns]=s;let he=(x as usize).abs_diff(goal.0)+(y as usize).abs_diff(goal.1);q.push((std::cmp::Reverse(nc+he),std::cmp::Reverse(nc),ns));}}
    }
    if g[gi]==usize::MAX{return Vec::new();}let mut ids=vec![gi];let mut cur=gi;while cur!=si{cur=prev[cur];ids.push(cur);}ids.reverse();ids.into_iter().map(|i|(i%w,i/w)).collect()
}
