//! 班表與路網的二進位格式（i32 陣列，little-endian）：原生指令 `encode` 寫出、瀏覽器讀進 WASM。改了排列就把版本加一。
//! 版本｜節點數｜邊數｜每邊 (a, b, 公尺, 種類, 單線)｜車數｜每車 (車種, 快車, 山海線, 停靠數, 每站 (節點, 到秒, 開秒))

use crate::net::{Edge, Network, Stop, Train};

pub const VERSION: i32 = 1;

pub fn encode(net: &Network, trains: &[Train]) -> Vec<i32> {
    let mut out = vec![VERSION, net.nodes as i32, net.edges.len() as i32];
    for e in &net.edges {
        out.extend([e.a as i32, e.b as i32, e.metres as i32, i32::from(e.kind), i32::from(e.single)]);
    }
    out.push(trains.len() as i32);
    for t in trains {
        out.extend([t.class as i32, i32::from(t.express), i32::from(t.line), t.stops.len() as i32]);
        for s in &t.stops {
            out.extend([s.node as i32, s.arr, s.dep]);
        }
    }
    out
}

/// 版本不對、長度不夠、節點超出範圍回 None
pub fn decode(data: &[i32]) -> Option<(Network, Vec<Train>)> {
    let mut it = data.iter().copied();
    let mut next = move || it.next();
    if next()? != VERSION {
        return None;
    }
    let nodes = usize::try_from(next()?).ok()?;
    let node = |v: i32| u32::try_from(v).ok().filter(|&n| (n as usize) < nodes);
    let edges = (0..next()?)
        .map(|_| {
            Some(Edge {
                a: node(next()?)?,
                b: node(next()?)?,
                metres: u32::try_from(next()?).ok()?,
                kind: u8::try_from(next()?).ok()?,
                single: next()? != 0,
            })
        })
        .collect::<Option<Vec<_>>>()?;
    let trains = (0..next()?)
        .map(|_| {
            let (class, express, line) = (u32::try_from(next()?).ok()?, next()? != 0, u8::try_from(next()?).ok()?);
            let stops = (0..next()?)
                .map(|_| {
                    Some(Stop {
                        node: node(next()?)?,
                        arr: next()?,
                        dep: next()?,
                    })
                })
                .collect::<Option<Vec<_>>>()?;
            Some(Train { class, express, line, stops })
        })
        .collect::<Option<Vec<_>>>()?;
    Some((Network { nodes, edges }, trains))
}
