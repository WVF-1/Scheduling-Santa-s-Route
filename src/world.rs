use serde_json::Value;
use std::{error::Error, fs, path::Path};

#[derive(Clone,Debug,Default)]
pub struct WorldMap { pub borders:Vec<Vec<(f64,f64)>> }

pub fn load_world(path:&Path)->Result<WorldMap,Box<dyn Error>>{
    let raw:Value=serde_json::from_slice(&fs::read(path)?)?;
    let mut borders=Vec::new();
    if let Some(features)=raw.get("features").and_then(Value::as_array){
        for feature in features{
            let Some(geometry)=feature.get("geometry") else{continue};
            let Some(kind)=geometry.get("type").and_then(Value::as_str) else{continue};
            let Some(coords)=geometry.get("coordinates") else{continue};
            match kind{
                "Polygon"=>if let Some(rings)=coords.as_array(){if let Some(ring)=rings.first(){append_ring(ring,&mut borders);}},
                "MultiPolygon"=>if let Some(polys)=coords.as_array(){for poly in polys{if let Some(ring)=poly.as_array().and_then(|r|r.first()){append_ring(ring,&mut borders);}}},
                _=>{}
            }
        }
    }
    if borders.is_empty(){return Err("world boundary data contains no polygon rings".into());}
    Ok(WorldMap{borders})
}

fn append_ring(value:&Value,out:&mut Vec<Vec<(f64,f64)>>){
    let Some(points)=value.as_array() else{return;};let mut segment=Vec::new();
    for p in points{let Some(a)=p.as_array() else{continue;};if a.len()<2{continue;}let (Some(lon),Some(lat))=(a[0].as_f64(),a[1].as_f64()) else{continue;};
        if let Some(prev)=segment.last(){let prev:(f64,f64)=*prev;if (lon-prev.0).abs()>180.0{if segment.len()>1{out.push(std::mem::take(&mut segment));}else{segment.clear();}}}
        segment.push((lon,lat));
    }
    if segment.len()>1{out.push(segment);}
}
