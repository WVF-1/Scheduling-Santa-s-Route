use crate::{algorithms::{BUILDERS,IMPROVERS},drone::{DroneResult,Rect as NoFlyRect},model::{city_coord,metrics,mst_lower_bound,City,Problem,DEPOT},world::WorldMap,BenchRun,RouteResult,SearchPoint};
use plotters::{coord::{Shift,types::RangedCoordf64},prelude::*,style::{register_font,FontStyle,text_anchor::{HPos,Pos,VPos}}};
use std::{collections::HashMap,error::Error,fs,path::{Path,PathBuf}};

const NIGHT:RGBColor=RGBColor(8,17,31);
const OCEAN:RGBColor=RGBColor(9,26,43);
const BORDER:RGBColor=RGBColor(92,128,141);
const ICE:RGBColor=RGBColor(229,244,247);
const PINE:RGBColor=RGBColor(41,159,105);
const RED:RGBColor=RGBColor(244,92,96);
const GOLD:RGBColor=RGBColor(245,188,83);
const PINK:RGBColor=RGBColor(236,134,169);
const BLUE:RGBColor=RGBColor(103,176,223);
const SILVER:RGBColor=RGBColor(185,202,211);
const CYAN:RGBColor=RGBColor(76,214,221);
const VIOLET:RGBColor=RGBColor(171,143,226);
const FAMILY:[RGBColor;11]=[RED,PINK,GOLD,BLUE,CYAN,PINE,ICE,SILVER,RGBColor(243,142,61),RGBColor(69,205,143),VIOLET];
const RADIUS_KM:f64=6371.0088;
type Area=DrawingArea<BitMapBackend<'static>,Shift>;
type Chart<'a>=ChartContext<'a,BitMapBackend<'static>,Cartesian2d<RangedCoordf64,RangedCoordf64>>;

#[derive(Clone,Copy)]struct Bounds{x0:f64,x1:f64,y0:f64,y1:f64}

pub fn init_fonts(){
    let get=|files:&[&str]|->&'static[u8]{let b=files.iter().find_map(|p|std::fs::read(p).ok()).unwrap_or_else(||panic!("Arial or DejaVu Sans is needed to draw figure labels"));Box::leak(b.into_boxed_slice())};
    register_font("sans-serif",FontStyle::Normal,get(&["/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf","C:/Windows/Fonts/arial.ttf"])).ok().unwrap();
    register_font("sans-serif",FontStyle::Bold,get(&["/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf","C:/Windows/Fonts/arialbd.ttf"])).ok().unwrap();
}

fn root(dir:&Path,file:&'static str,size:(u32,u32),title:&str)->Area{
    let path:PathBuf=dir.join(file);let path=Box::leak(path.to_string_lossy().into_owned().into_boxed_str());
    let full=BitMapBackend::new(path,size).into_drawing_area();full.fill(&NIGHT).unwrap();let (header,content)=full.split_vertically(70);
    header.draw(&Text::new(title.to_string(),(28,36),TextStyle::from(("sans-serif",28).into_font().style(FontStyle::Bold)).color(&ICE).pos(Pos::new(HPos::Left,VPos::Center)))).unwrap();content.fill(&OCEAN).unwrap();content
}

fn map_chart<'a>(area:&'a Area,b:Bounds,show_axes:bool)->Chart<'a>{
    let mut c=ChartBuilder::on(area).margin(if show_axes{18}else{3}).x_label_area_size(if show_axes{34}else{0}).y_label_area_size(if show_axes{42}else{0}).build_cartesian_2d(b.x0..b.x1,b.y0..b.y1).unwrap();
    let mut mesh=c.configure_mesh();mesh.disable_mesh();
    if show_axes{mesh.x_desc("longitude").y_desc("latitude").label_style(("sans-serif",11).into_font().color(&ICE)).axis_style(&BORDER.mix(0.6)).draw().unwrap();}else{mesh.x_labels(0).y_labels(0).draw().unwrap();}
    c
}
fn draw_borders(c:&mut Chart<'_>,map:&WorldMap){let _=c.draw_series(map.borders.iter().map(|line|PathElement::new(line.clone(),BORDER.mix(0.52).stroke_width(1))));}
fn city_size(pop:u64)->i32{(3.0+1.8*((pop.max(1) as f64)/100_000.0).max(1.0).log10()).round().clamp(3.0,9.0) as i32}
fn draw_cities(c:&mut Chart<'_>,p:&Problem,color:RGBColor){let _=c.draw_series(p.cities.iter().map(|x|Circle::new((x.longitude,x.latitude),city_size(x.population_estimate),color.mix(0.88).filled())));}
fn draw_pole(c:&mut Chart<'_>){let _=c.draw_series(std::iter::once(Circle::new(DEPOT,7,RED.filled())));let _=c.plotting_area().draw(&Text::new("NORTH POLE",(DEPOT.0+5.0,DEPOT.1-2.0),TextStyle::from(("sans-serif",12).into_font().style(FontStyle::Bold)).color(&ICE)));}

fn route_edges(c:&mut Chart<'_>,p:&Problem,route:&[usize],color:RGBColor,width:u32){
    if route.is_empty(){return;}
    let mut nodes=Vec::with_capacity(route.len()+2);nodes.push(DEPOT);nodes.extend(route.iter().map(|&i|city_coord(p,i)));nodes.push(DEPOT);
    for edge in nodes.windows(2){let pts=great_circle(edge[0],edge[1]);let mut part=Vec::new();
        for point in pts{if let Some(prev)=part.last(){let prev:(f64,f64)=*prev;if (point.0-prev.0).abs()>180.0{if part.len()>1{let _=c.draw_series(std::iter::once(PathElement::new(std::mem::take(&mut part),color.stroke_width(width))));}else{part.clear();}}}part.push(point);}
        if part.len()>1{let _=c.draw_series(std::iter::once(PathElement::new(part,color.stroke_width(width))));}
    }
}
fn great_circle(a:(f64,f64),b:(f64,f64))->Vec<(f64,f64)>{
    let (lat1,lon1,lat2,lon2)=(a.1.to_radians(),a.0.to_radians(),b.1.to_radians(),b.0.to_radians());
    let v1=[lat1.cos()*lon1.cos(),lat1.cos()*lon1.sin(),lat1.sin()];let v2=[lat2.cos()*lon2.cos(),lat2.cos()*lon2.sin(),lat2.sin()];
    let dot=(v1[0]*v2[0]+v1[1]*v2[1]+v1[2]*v2[2]).clamp(-1.0,1.0);let omega=dot.acos();let steps=((omega*RADIUS_KM/800.0).ceil() as usize).clamp(2,40);let mut pts=Vec::with_capacity(steps+1);
    for k in 0..=steps{let t=k as f64/steps as f64;let (x,y,z)=if omega<1e-8{(v1[0],v1[1],v1[2])}else{let s=((1.0-t)*omega).sin()/omega.sin();let q=(t*omega).sin()/omega.sin();(s*v1[0]+q*v2[0],s*v1[1]+q*v2[1],s*v1[2]+q*v2[2])};pts.push((y.atan2(x).to_degrees(),z.atan2((x*x+y*y).sqrt()).to_degrees()));}pts
}
fn draw_zone(c:&mut Chart<'_>,r:NoFlyRect){let _=c.draw_series(std::iter::once(Rectangle::new([(r.west,r.south),(r.east,r.north)],RED.mix(0.30).filled())));let _=c.draw_series(std::iter::once(Rectangle::new([(r.west,r.south),(r.east,r.north)],RED.stroke_width(2))));}
fn short(name:&str)->String{match name{"Population ↓"=>"Pop down".into(),"Population ↑"=>"Pop up".into(),"North–South"=>"N-S".into(),"East–West"=>"E-W".into(),"Snake sweep"=>"Snake".into(),"Straight-line"=>"Straight".into(),"Least turns"=>"Turns".into(),"Nearest neighbor"=>"Nearest".into(),"Cheapest insertion"=>"Cheapest".into(),"Hilbert curve"=>"Hilbert".into(),_=>name.into()}}

pub fn generate(dir:&Path,map:&WorldMap,cities:&[City],showcase:&Problem,builders:&[RouteResult],runs:&[BenchRun],anneal_trace:&[(usize,f64)],aco_problem:&Problem,pheromone:&[Vec<Vec<f64>>],searches:&[SearchPoint],detour:&[(f64,f64)],drone:&DroneResult,python_ms:&HashMap<String,f64>,final_route:&RouteResult)->Result<(),Box<dyn Error>>{
    fs::create_dir_all(dir)?;
    fig01(dir,map,cities)?;fig02(dir,map,showcase)?;fig03(dir,builders)?;fig04(dir,showcase,builders)?;
    fig05(dir,map,cities)?;fig06(dir,anneal_trace)?;fig07(dir,map,aco_problem,pheromone)?;fig08(dir,searches)?;
    fig09(dir,runs)?;fig10(dir,map,detour)?;fig11(dir,map,drone)?;fig12(dir,runs)?;
    fig13(dir,python_ms)?;fig14(dir,map,showcase,final_route)?;Ok(())
}

// 1. Real-world city map with a North Pole depot.
fn fig01(dir:&Path,map:&WorldMap,cities:&[City])->Result<(),Box<dyn Error>>{
    let a=root(dir,"01_north_pole_map.png",(1500,850),"North Pole Map");let p=Problem{cities:cities.to_vec(),distances:vec![]};let mut c=map_chart(&a,Bounds{x0:-180.0,x1:180.0,y0:-60.0,y1:90.0},true);draw_borders(&mut c,map);draw_cities(&mut c,&p,GOLD);draw_pole(&mut c);
    let mut ranked=cities.to_vec();ranked.sort_by_key(|x|std::cmp::Reverse(x.population_estimate));let mut label_spots:Vec<(f64,f64)>=Vec::new();for x in ranked{let spaced=label_spots.iter().all(|(lon,lat)|((x.longitude-lon)*x.latitude.to_radians().cos()).hypot(x.latitude-lat)>17.0);if spaced{let _=c.plotting_area().draw(&Text::new(x.name.clone(),(x.longitude+2.0,x.latitude+1.2),TextStyle::from(("sans-serif",10).into_font()).color(&ICE)));label_spots.push((x.longitude,x.latitude));if label_spots.len()==7{break;}}}
    let _=c.plotting_area().draw(&Text::new("100 Natural Earth cities · marker area tracks population estimate",(-176.0,-56.0),TextStyle::from(("sans-serif",12).into_font()).color(&ICE)));
    a.present()?;Ok(())
}

// 2. Small multiples show the geographic spread of the builders.
fn fig02(dir:&Path,map:&WorldMap,p:&Problem)->Result<(),Box<dyn Error>>{
    let a=root(dir,"02_builder_routes.png",(1800,1040),"Builder Routes");let panels=a.split_evenly((2,4));
    let names=["Random","Population ↓","Population ↑","North–South","East–West","Snake sweep","Nearest neighbor","Cheapest insertion"];
    for (k,panel) in panels.iter().enumerate(){let mut c=map_chart(panel,Bounds{x0:-180.0,x1:180.0,y0:-60.0,y1:90.0},false);draw_borders(&mut c,map);let route=crate::algorithms::build_route(names[k],p,20261209);route_edges(&mut c,p,&route,FAMILY[k],2);draw_cities(&mut c,p,FAMILY[k]);let _=c.plotting_area().draw(&Text::new(names[k].to_string(),(-172.0,82.0),TextStyle::from(("sans-serif",16).into_font().style(FontStyle::Bold)).color(&ICE)));}
    a.present()?;Ok(())
}

// 3. Distance and population-weighted waiting-time trade-off.
fn fig03(dir:&Path,rows:&[RouteResult])->Result<(),Box<dyn Error>>{
    let a=root(dir,"03_distance_vs_wait.png",(1240,760),"Distance vs Wait");let xmax=rows.iter().map(|r|r.metrics.distance_km).fold(0.0,f64::max)*1.08;let ymax=rows.iter().map(|r|r.metrics.weighted_wait_hours).fold(0.0,f64::max)*1.10;
    let mut c=ChartBuilder::on(&a).margin(28).x_label_area_size(50).y_label_area_size(70).build_cartesian_2d(0f64..xmax,0f64..ymax).unwrap();c.configure_mesh().x_desc("total route distance (km)").y_desc("population-weighted wait (hours)").axis_style(&BORDER).light_line_style(&ICE.mix(0.08)).label_style(("sans-serif",13).into_font().color(&ICE)).draw()?;
    for (i,r) in rows.iter().enumerate(){let m=r.metrics;let col:RGBColor=FAMILY[i%FAMILY.len()];let _=c.draw_series(std::iter::once(Circle::new((m.distance_km,m.weighted_wait_hours),7,col.filled()))).unwrap().label(r.name.clone()).legend(move|(x,y)|Circle::new((x+8,y),5,col.filled()));}
    c.configure_series_labels().position(SeriesLabelPosition::UpperRight).background_style(&NIGHT).border_style(&BORDER).label_font(("sans-serif",12).into_font().color(&ICE)).draw()?;a.present()?;Ok(())
}

// 4. Linear-scale distance, mission-time and runtime scorecards.
fn fig04(dir:&Path,p:&Problem,rows:&[RouteResult])->Result<(),Box<dyn Error>>{
    let a=root(dir,"04_builder_scorecard.png",(1600,820),"Builder Scorecard");let panels=a.split_evenly((1,3));let names=rows.iter().map(|r|short(&r.name)).collect::<Vec<_>>();
    let maxd=rows.iter().map(|r|r.metrics.distance_km).fold(mst_lower_bound(p),f64::max)*1.06;
    for (idx,panel) in panels.iter().enumerate(){let (label,max)=match idx{0=>("route distance (km)",maxd),1=>("mission time (hours)",rows.iter().map(|r|r.metrics.mission_hours).fold(0.0,f64::max)*1.08),_=>("compute time (ms)",rows.iter().map(|r|r.compute_ms).fold(0.01,f64::max)*1.15)};
        let mut c=ChartBuilder::on(panel).margin(20).x_label_area_size(82).y_label_area_size(56).build_cartesian_2d(0usize..rows.len(),0f64..max).unwrap();c.configure_mesh().disable_x_mesh().y_desc(label).x_labels(rows.len()).x_label_formatter(&|x|names.get(*x).cloned().unwrap_or_default()).label_style(("sans-serif",10).into_font().color(&ICE)).axis_style(&BORDER).draw()?;
        for (i,r) in rows.iter().enumerate(){let value=match idx{0=>r.metrics.distance_km,1=>r.metrics.mission_hours,_=>r.compute_ms};let _=c.draw_series(std::iter::once(Rectangle::new([(i,0.0),(i+1,value)],FAMILY[i%FAMILY.len()].filled())));}
        if idx==0{let lower=mst_lower_bound(p);let _=c.draw_series(std::iter::once(PathElement::new(vec![(0,lower),(rows.len(),lower)],ICE.stroke_width(2))));}
    }
    a.present()?;Ok(())
}

// 5. Nearest-neighbor route before and after 2-opt.
fn fig05(dir:&Path,map:&WorldMap,cities:&[City])->Result<(),Box<dyn Error>>{
    let ids:Vec<usize>=cities.iter().enumerate().filter(|(_,c)|c.latitude>15.0&&c.longitude< -20.0&&c.longitude> -150.0).map(|(i,_)|i).take(24).collect();let ids=if ids.len()>=12{ids}else{crate::model::random_problem_indices(cities.len(),24,1901)};let p=crate::model::make_problem(cities,&ids)?;
    let before=crate::algorithms::build_route("Nearest neighbor",&p,10);let mut after=before.clone();crate::algorithms::two_opt(&p,&mut after);
    let a=root(dir,"05_two_opt_untangles.png",(1500,760),"2-Opt Untangles Routes");let panels=a.split_evenly((1,2));
    for (i,panel) in panels.iter().enumerate(){let b=bounds_of_problem(&p);let mut c=map_chart(panel,b,false);draw_borders(&mut c,map);draw_cities(&mut c,&p,BLUE);route_edges(&mut c,&p,if i==0{&before}else{&after},if i==0{RED}else{PINE},3);let title=if i==0{format!("Before · {:.0} km",metrics(&p,&before).distance_km)}else{format!("After · {:.0} km",metrics(&p,&after).distance_km)};let _=c.plotting_area().draw(&Text::new(title,(b.x0+2.0,b.y1-2.0),TextStyle::from(("sans-serif",16).into_font().style(FontStyle::Bold)).color(&ICE)));}
    a.present()?;Ok(())
}

fn bounds_of_problem(p:&Problem)->Bounds{let mut b=Bounds{x0:f64::INFINITY,x1:f64::NEG_INFINITY,y0:f64::INFINITY,y1:f64::NEG_INFINITY};for c in &p.cities{b.x0=b.x0.min(c.longitude);b.x1=b.x1.max(c.longitude);b.y0=b.y0.min(c.latitude);b.y1=b.y1.max(c.latitude);}let dx=(b.x1-b.x0).max(10.0)*0.12;let dy=(b.y1-b.y0).max(10.0)*0.12;Bounds{x0:(b.x0-dx).max(-180.0),x1:(b.x1+dx).min(180.0),y0:(b.y0-dy).max(-60.0),y1:(b.y1+dy).min(88.0)}}

// 6. Linear iteration trace plus the cooling schedule.
fn fig06(dir:&Path,trace:&[(usize,f64)])->Result<(),Box<dyn Error>>{
    let a=root(dir,"06_annealing_cost_curve.png",(1300,800),"Annealing Cost Curve");let panels=a.split_evenly((2,1));
    let xmax=trace.last().map(|p|p.0).unwrap_or(1) as f64;let ymin=trace.iter().map(|p|p.1).fold(f64::INFINITY,f64::min)*0.98;let ymax=trace.iter().map(|p|p.1).fold(0.0,f64::max)*1.02;
    let mut c=ChartBuilder::on(&panels[0]).margin(15).x_label_area_size(38).y_label_area_size(72).build_cartesian_2d(0f64..xmax,ymin..ymax).unwrap();c.configure_mesh().x_desc("proposal number").y_desc("best route distance (km)").axis_style(&BORDER).label_style(("sans-serif",12).into_font().color(&ICE)).draw()?;let _=c.draw_series(LineSeries::new(trace.iter().map(|p|(p.0 as f64,p.1)),GOLD.stroke_width(3)));
    let start=(ymax-ymin)*0.22;let temp:Vec<(f64,f64)>=trace.iter().map(|(i,_)|{let t=*i as f64/xmax;( *i as f64,start*(1.0/start).powf(t))}).collect();let mut c=ChartBuilder::on(&panels[1]).margin(15).x_label_area_size(38).y_label_area_size(72).build_cartesian_2d(0f64..xmax,0f64..start*1.08).unwrap();c.configure_mesh().x_desc("proposal number").y_desc("acceptance temperature (km)").axis_style(&BORDER).label_style(("sans-serif",12).into_font().color(&ICE)).draw()?;let _=c.draw_series(LineSeries::new(temp,CYAN.stroke_width(3)));
    a.present()?;Ok(())
}

// 7. ACO pheromone edges at three training stages.
fn fig07(dir:&Path,map:&WorldMap,p:&Problem,snapshots:&[Vec<Vec<f64>>])->Result<(),Box<dyn Error>>{
    let a=root(dir,"07_ant_trails_emerge.png",(1800,760),"Ant Trails Emerge");let panels=a.split_evenly((1,3));let b=bounds_of_problem(p);let labels=["Start","Middle","Finish"];
    for k in 0..3{let mut c=map_chart(&panels[k],b,false);draw_borders(&mut c,map);draw_cities(&mut c,p,SILVER);let empty=vec![vec![1.0;p.cities.len()+1];p.cities.len()+1];let ph=snapshots.get(k).unwrap_or(&empty);let mut edges=Vec::new();let n=p.cities.len();for i in 0..=n{for j in i+1..=n{edges.push((ph[i][j],i,j));}}edges.sort_by(|a,b|b.0.total_cmp(&a.0));let max=edges.first().map(|x|x.0).unwrap_or(1.0);for (v,i,j) in edges.into_iter().take(140){if v<=0.0{continue;}let a0=if i==0{DEPOT}else{(p.cities[i-1].longitude,p.cities[i-1].latitude)};let b0=if j==0{DEPOT}else{(p.cities[j-1].longitude,p.cities[j-1].latitude)};let col=PINE.mix((v/max).clamp(0.12,0.85));let _=c.draw_series(std::iter::once(PathElement::new(vec![a0,b0],col.stroke_width(1+(4.0*v/max) as u32))));}let _=c.plotting_area().draw(&Text::new(labels[k],(b.x0+1.0,b.y1-2.0),TextStyle::from(("sans-serif",16).into_font().style(FontStyle::Bold)).color(&ICE)));}
    a.present()?;Ok(())
}

// 8. Weighted A* epsilon versus quality and expanded states.
fn fig08(dir:&Path,rows:&[SearchPoint])->Result<(),Box<dyn Error>>{
    let a=root(dir,"08_weighted_astar_tradeoff.png",(1420,760),"Weighted A* Tradeoff");let panels=a.split_evenly((1,2));let eps=[1.0,1.2,1.5,2.0,3.0];let means:Vec<(f64,f64)>=eps.iter().map(|e|(*e,mean(rows.iter().filter(|r|(r.epsilon-e).abs()<1e-8).map(|r|r.gap_pct)))).collect();let nodes:Vec<(f64,f64)>=eps.iter().map(|e|(*e,mean(rows.iter().filter(|r|(r.epsilon-e).abs()<1e-8).map(|r|r.expanded as f64)))).collect();
    let mut c=ChartBuilder::on(&panels[0]).margin(20).x_label_area_size(45).y_label_area_size(65).build_cartesian_2d(0.9f64..3.1f64,0f64..means.iter().map(|p|p.1).fold(1.0,f64::max)*1.15).unwrap();c.configure_mesh().x_desc("heuristic weight ε").y_desc("mean route gap vs exact (%)").axis_style(&BORDER).label_style(("sans-serif",12).into_font().color(&ICE)).draw()?;let _=c.draw_series(LineSeries::new(means.clone(),BLUE.stroke_width(3)));let _=c.draw_series(means.iter().map(|p|Circle::new(*p,5,BLUE.filled())));
    let ymax=nodes.iter().map(|p|p.1).fold(0.0,f64::max)*1.15;let mut c=ChartBuilder::on(&panels[1]).margin(20).x_label_area_size(45).y_label_area_size(65).build_cartesian_2d(0.9f64..3.1f64,0f64..ymax.max(1.0)).unwrap();c.configure_mesh().x_desc("heuristic weight ε").y_desc("mean states expanded").axis_style(&BORDER).label_style(("sans-serif",12).into_font().color(&ICE)).draw()?;let _=c.draw_series(LineSeries::new(nodes.clone(),GOLD.stroke_width(3)));let _=c.draw_series(nodes.iter().map(|p|Circle::new(*p,5,GOLD.filled())));
    a.present()?;Ok(())
}

fn mean(vals:impl Iterator<Item=f64>)->f64{let v:Vec<f64>=vals.collect();if v.is_empty(){0.0}else{v.iter().sum::<f64>()/v.len() as f64}}

// 9. Heatmap compares every builder with both local improvers.
fn fig09(dir:&Path,runs:&[BenchRun])->Result<(),Box<dyn Error>>{
    let a=root(dir,"09_builder_improver_grid.png",(1450,850),"Builder–Improver Grid");let names:Vec<&str>=BUILDERS.to_vec();let mut vals=vec![vec![0.0;3];names.len()];for (i,name) in names.iter().enumerate(){for (j,improver) in IMPROVERS.iter().enumerate(){vals[i][j]=mean(runs.iter().filter(|r|r.builder==*name&&r.improver==*improver).map(|r|r.gap_pct));}}
    let max=vals.iter().flatten().copied().fold(1.0,f64::max);let mut c=ChartBuilder::on(&a).margin(24).x_label_area_size(108).y_label_area_size(150).build_cartesian_2d(0f64..3.0f64,0f64..names.len() as f64).unwrap();c.configure_mesh().disable_mesh().x_desc("Mean percent above MST lower bound · 30 instances").x_labels(3).x_label_formatter(&|x|IMPROVERS[(*x as usize).min(2)].to_string()).y_labels(names.len()).y_label_formatter(&|y|names.get(names.len()-1-(*y as usize).min(names.len()-1)).map(|n|short(n)).unwrap_or_default()).label_style(("sans-serif",12).into_font().color(&ICE)).draw()?;
    for (i,row) in vals.iter().enumerate(){for (j,v) in row.iter().enumerate(){let t=(v/max).clamp(0.0,1.0);let color=RGBColor((17.0+220.0*t) as u8,(52.0+140.0*(1.0-t)) as u8,(67.0+35.0*(1.0-t)) as u8);let y=(names.len()-1-i) as f64;let _=c.draw_series(std::iter::once(Rectangle::new([(j as f64,y),(j as f64+1.0,y+1.0)],color.filled())));let _=c.draw_series(std::iter::once(Text::new(format!("{v:.0}%"),(j as f64+0.5,y+0.5),TextStyle::from(("sans-serif",12).into_font()).color(&ICE).pos(Pos::new(HPos::Center,VPos::Center)))));}}
    a.present()?;Ok(())
}

// 10. Visibility-graph route around illustrative restricted areas.
fn fig10(dir:&Path,map:&WorldMap,path:&[(f64,f64)])->Result<(),Box<dyn Error>>{
    let a=root(dir,"10_no_fly_zone_detours.png",(1350,820),"No-Fly Zone Detours");let b=Bounds{x0:-130.0,x1:-60.0,y0:22.0,y1:55.0};let mut c=map_chart(&a,b,true);draw_borders(&mut c,map);for z in crate::drone::US_ZONES{draw_zone(&mut c,z);}
    for (i,pair) in [((-122.33,47.61),(-71.06,42.36))].iter().enumerate(){let direct=great_circle(pair.0,pair.1);let _=c.draw_series(LineSeries::new(direct,RED.mix(0.75).stroke_width(2)));let _=c.draw_series(LineSeries::new(path.to_vec(),PINE.stroke_width(4)));for (pt,col) in [(pair.0,GOLD),(pair.1,GOLD)]{let _=c.draw_series(std::iter::once(Circle::new(pt,7,col.filled())));}let _=i;}
    let _=c.plotting_area().draw(&Text::new("Illustrative restricted zones · not legal airspace data",(-128.0,23.4),TextStyle::from(("sans-serif",12).into_font()).color(&ICE)));a.present()?;Ok(())
}

// 11. Drone-inspired Q-learning around static no-fly cells.
fn fig11(dir:&Path,map:&WorldMap,d:&DroneResult)->Result<(),Box<dyn Error>>{
    let a=root(dir,"11_drone_learns_detours.png",(1550,820),"Drone Learns Detours");let panels=a.split_evenly((1,2));let reward_min=d.rewards.iter().map(|p|p.1).fold(0.0,f64::min);let reward_max=d.rewards.iter().map(|p|p.1).fold(0.0,f64::max);
    let mut c=ChartBuilder::on(&panels[0]).margin(22).x_label_area_size(45).y_label_area_size(68).build_cartesian_2d(0f64..1600f64,(reward_min-4.0)..(reward_max+4.0)).unwrap();c.configure_mesh().x_desc("training episode").y_desc("mean reward (20 episodes)").axis_style(&BORDER).label_style(("sans-serif",12).into_font().color(&ICE)).draw()?;let _=c.draw_series(LineSeries::new(d.rewards.iter().map(|p|(p.0 as f64,p.1)),PINE.stroke_width(3)));
    let b=Bounds{x0:-130.0,x1:-60.0,y0:22.0,y1:55.0};let mut c=map_chart(&panels[1],b,false);draw_borders(&mut c,map);for z in crate::drone::US_ZONES{draw_zone(&mut c,z);}let _=c.draw_series(LineSeries::new(d.astar_path.clone(),BLUE.stroke_width(3)));let _=c.draw_series(LineSeries::new(d.learned_path.clone(),PINE.stroke_width(4)));let _=c.plotting_area().draw(&Text::new(format!("last-100 success: {:.0}%",d.success_last_100*100.0),(-128.0,52.5),TextStyle::from(("sans-serif",14).into_font().style(FontStyle::Bold)).color(&ICE)));
    a.present()?;Ok(())
}

// 12. Route quality versus ordinary elapsed milliseconds.
fn fig12(dir:&Path,runs:&[BenchRun])->Result<(),Box<dyn Error>>{
    let a=root(dir,"12_quality_vs_compute_time.png",(1350,800),"Quality vs Compute Time");let maxx=runs.iter().map(|r|r.compute_ms).fold(1.0,f64::max)*1.07;let maxy=runs.iter().map(|r|r.gap_pct).fold(1.0,f64::max)*1.08;
    let mut c=ChartBuilder::on(&a).margin(26).x_label_area_size(54).y_label_area_size(75).build_cartesian_2d(0f64..maxx,0f64..maxy).unwrap();c.configure_mesh().x_desc("compute time (milliseconds, linear scale)").y_desc("route distance above MST bound (%)").axis_style(&BORDER).light_line_style(&ICE.mix(0.07)).label_style(("sans-serif",13).into_font().color(&ICE)).draw()?;
    for (name,col) in [("None",RED),("2-opt",BLUE),("Or-opt",SILVER),("2-opt seed",PINE)]{let points=runs.iter().filter(|r|r.improver==name).map(|r|(r.compute_ms,r.gap_pct));let _=c.draw_series(points.map(|p|Circle::new(p,3,col.mix(0.68).filled()))).unwrap().label(name).legend(move|(x,y)|Circle::new((x+8,y),4,col.filled()));}
    c.configure_series_labels().position(SeriesLabelPosition::UpperRight).background_style(&NIGHT).border_style(&BORDER).label_font(("sans-serif",13).into_font().color(&ICE)).draw()?;a.present()?;Ok(())
}

// 13. Direct, checksum-verified Python and Rust timings.
fn fig13(dir:&Path,times:&HashMap<String,f64>)->Result<(),Box<dyn Error>>{
    let a=root(dir,"13_rust_vs_python_speed.png",(1300,780),"Rust vs Python Speed");let names=["Nearest neighbor — Rust","Nearest neighbor — Python","2-opt — Rust","2-opt — Python"];let max=names.iter().filter_map(|n|times.get(*n)).copied().fold(0.001,f64::max)*1.15;
    let mut c=ChartBuilder::on(&a).margin(24).x_label_area_size(48).y_label_area_size(195).build_cartesian_2d(0f64..max,-0.5f64..3.5f64).unwrap();c.configure_mesh().disable_y_mesh().x_desc("mean elapsed time per run (ms, linear)").y_labels(names.len()).y_label_formatter(&|y|names.get((*y).round().clamp(0.0,3.0) as usize).unwrap_or(&"").to_string()).label_style(("sans-serif",13).into_font().color(&ICE)).axis_style(&BORDER).draw()?;
    for (i,name) in names.iter().enumerate(){let val=times.get(*name).copied().unwrap_or(0.0);let col=if name.ends_with("Rust"){BLUE}else{GOLD};let y=i as f64;let _=c.draw_series(std::iter::once(Rectangle::new([(0.0,y-0.5),(val,y+0.5)],col.filled())));let _=c.draw_series(std::iter::once(Text::new(format!("{val:.4} ms"),(val+max*0.012,y),TextStyle::from(("sans-serif",12).into_font()).color(&ICE))));}
    a.present()?;Ok(())
}

// 14. Final all-city world route and depot handoff.
fn fig14(dir:&Path,map:&WorldMap,p:&Problem,r:&RouteResult)->Result<(),Box<dyn Error>>{
    let a=root(dir,"14_santas_final_route.png",(1600,900),"Santa’s Final Route");let mut c=map_chart(&a,Bounds{x0:-180.0,x1:180.0,y0:-60.0,y1:90.0},true);draw_borders(&mut c,map);route_edges(&mut c,p,&r.route,RED,2);draw_cities(&mut c,p,GOLD);draw_pole(&mut c);
    let _=c.plotting_area().draw(&Text::new(format!("{} · {:.0} km · {:.1} h mission · {:.1} h population-weighted wait",r.name,r.metrics.distance_km,r.metrics.mission_hours,r.metrics.weighted_wait_hours),(-176.0,-53.0),TextStyle::from(("sans-serif",13).into_font()).color(&ICE)));
    a.present()?;Ok(())
}
