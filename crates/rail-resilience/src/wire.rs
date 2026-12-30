//! 班表與路網的二進位格式（i32 陣列，little-endian）：原生指令 `encode` 寫出、瀏覽器讀進 WASM。改了排列就把版本加一。
//! 版本｜節點數｜邊數｜每邊 (a, b, 公尺, 種類, 單線)｜車數｜每車 (車種, 快車, 山海線, 停靠數, 每站 (節點, 到秒, 開秒))

use crate::net::{Edge, Network, Stop, Train};

/// 二進位格式的版本號
pub const VERSION: i32 = 1;

/// `decode` 收的上限。超過就當成壞檔：節點數不用任何位元組就能宣告很大；里程、時間太大的話後面相加會溢位
pub const MAX_NODES: usize = 10_000;
/// 每條邊長度的上限（公尺），超過就拒收
pub const MAX_METRES: u32 = 100_000;
/// 到、開時刻的絕對值上限（秒，30 天）
pub const MAX_TIME: i32 = 30 * 86_400;

/// 把路網與班表編成 i32 陣列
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

/// 版本不對、長度不夠或有多、個數是負的、節點超出範圍、超過上面的上限，一律回 None
pub fn decode(data: &[i32]) -> Option<(Network, Vec<Train>)> {
    let mut it = data.iter().copied();
    let mut next = move || it.next();
    if next()? != VERSION {
        return None;
    }
    let nodes = usize::try_from(next()?).ok().filter(|&n| n <= MAX_NODES)?;
    let node = |v: i32| u32::try_from(v).ok().filter(|&n| (n as usize) < nodes);
    // 個數是負的就是壞檔；個數再大也不會先配置，讀不到資料就停
    let count = |v: i32| u32::try_from(v).ok();
    let edges = (0..count(next()?)?)
        .map(|_| {
            Some(Edge {
                a: node(next()?)?,
                b: node(next()?)?,
                metres: u32::try_from(next()?).ok().filter(|&m| m <= MAX_METRES)?,
                kind: u8::try_from(next()?).ok()?,
                single: next()? != 0,
            })
        })
        .collect::<Option<Vec<_>>>()?;
    let time = |v: i32| (-MAX_TIME..=MAX_TIME).contains(&v).then_some(v);
    let trains = (0..count(next()?)?)
        .map(|_| {
            let (class, express, line) = (u32::try_from(next()?).ok()?, next()? != 0, u8::try_from(next()?).ok()?);
            let stops = (0..count(next()?)?)
                .map(|_| {
                    Some(Stop {
                        node: node(next()?)?,
                        arr: time(next()?)?,
                        dep: time(next()?)?,
                    })
                })
                .collect::<Option<Vec<_>>>()?;
            Some(Train { class, express, line, stops })
        })
        .collect::<Option<Vec<_>>>()?;
    next().is_none().then_some((Network { nodes, edges }, trains))
}
