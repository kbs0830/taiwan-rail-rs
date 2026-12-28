//! 拿跑完的實際時刻回頭檢查物理約束（測試用，故意不共用引擎裡的判斷）。間隔的標準跟引擎一樣：
//! 跟車、會車取 min(標準, 表定)；表定本身就重疊或互換的地方（插值誤差）不算違反。

use crate::net::{Leg, Network};
use crate::sim::{Effect, Incident, Model, Params, Strategy};

#[derive(Clone, Copy)]
struct Seen<'a> {
    train: usize,
    leg: &'a Leg,
    t: i32,
    arr: i32,
}

impl Seen<'_> {
    /// 引擎裡同一條軌道的表定順序
    fn planned(&self) -> (i32, i32, usize) {
        (self.leg.dep, self.leg.arr, self.train)
    }
}

/// 回傳違反的項目（空的＝全部成立）
pub fn violations(net: &Network, model: &Model, params: Params, incident: Option<Incident>, strategy: Strategy) -> Vec<String> {
    let times = model.times(incident, strategy);
    let mut bad = Vec::new();
    let mut tracks = vec![Vec::new(); net.edges.len() * 2];
    for (train, (legs, done)) in model.legs().iter().zip(&times).enumerate() {
        for (k, (leg, at)) in legs.iter().zip(done).enumerate() {
            let Some((t, arr)) = *at else {
                bad.push(format!("車 {train} 第 {k} 段沒有走"));
                continue;
            };
            if t < leg.dep || arr < leg.arr {
                bad.push(format!("車 {train} 第 {k} 段早開或早到"));
            }
            if incident.is_some_and(|i| i.effect == Effect::Closure && i.edge == leg.edge && t >= i.start && t < i.start + i.duration) {
                bad.push(format!("車 {train} 在封閉時段進了邊 {}", leg.edge));
            }
            let q = leg.edge as usize * 2 + usize::from(!net.edges[leg.edge as usize].single && !leg.forward);
            tracks[q].push(Seen { train, leg, t, arr });
        }
    }
    for track in &mut tracks {
        track.sort_by_key(|s| (s.t, s.planned()));
        for (i, x) in track.iter().enumerate() {
            for y in &track[i + 1..] {
                let edge = x.leg.edge;
                if x.leg.forward == y.leg.forward {
                    // 同向：不能在邊中間穿過，進入與到達都要有間隔
                    let (dep, arr) = (y.leg.dep - x.leg.dep, y.leg.arr - x.leg.arr);
                    let need = if dep >= 0 { dep.min(params.follow) } else { params.follow };
                    if y.t - x.t < need {
                        bad.push(format!("邊 {edge}：車 {} 跟車 {} 的進入間隔 {} < {need}", y.train, x.train, y.t - x.t));
                    }
                    if dep < 0 || arr >= 0 {
                        let need = if dep < 0 { params.follow } else { arr.min(params.follow) };
                        if y.arr - x.arr < need {
                            bad.push(format!("邊 {edge}：車 {} 跟車 {} 的到達間隔 {} < {need}", y.train, x.train, y.arr - x.arr));
                        }
                    }
                } else {
                    // 單線對向：前車到了才能進
                    let gap = if x.planned() < y.planned() {
                        (y.leg.dep - x.leg.arr).min(params.meet)
                    } else {
                        params.meet
                    };
                    if y.t - x.arr < gap {
                        bad.push(format!("單線邊 {edge}：車 {} 與對向車 {} 間隔 {} < {gap}", y.train, x.train, y.t - x.arr));
                    }
                }
            }
        }
    }
    if strategy == Strategy::Overtake {
        narrow_nodes(model, &times, &mut bad);
        single_sections(net, model, &times, &mut bad);
    }
    bad
}

/// 單股道的節點：同向的車先到先走
fn narrow_nodes(model: &Model, times: &[Vec<Option<(i32, i32)>>], bad: &mut Vec<String>) {
    let mut through = std::collections::BTreeMap::<(u32, u32, bool), Vec<(i32, i32, usize)>>::new();
    for (train, (legs, done)) in model.legs().iter().zip(times).enumerate() {
        for (k, pair) in legs.windows(2).enumerate() {
            let node = model.from_node(&pair[1]);
            if let (false, Some(a), Some(b)) = (model.passable()[node as usize], done[k], done[k + 1]) {
                through.entry((node, pair[1].edge, pair[1].forward)).or_default().push((a.1, b.0, train));
            }
        }
    }
    for ((node, ..), mut list) in through {
        list.sort_unstable();
        for w in list.windows(2) {
            if w[0].0 < w[1].0 && w[0].1 > w[1].1 {
                bad.push(format!("節點 {node}：車 {} 在只有一股道的地方被車 {} 超過", w[0].2, w[1].2));
            }
        }
    }
}

/// 單線區段：對向車不能同時在裡面（表定就同時在的除外）
fn single_sections(net: &Network, model: &Model, times: &[Vec<Option<(i32, i32)>>], bad: &mut Vec<String>) {
    // 每條邊 → 走過它所在區段的（實際進, 實際出, 表定進, 表定出, 入口節點, 車）
    let mut inside = std::collections::BTreeMap::<Vec<u32>, Vec<(i32, i32, i32, i32, u32, usize)>>::new();
    for (train, (legs, done)) in model.legs().iter().zip(times).enumerate() {
        let mut k = 0;
        while k < legs.len() {
            let (first, last) = model.span(train, k);
            if net.edges[legs[k].edge as usize].single
                && let (Some(a), Some(b)) = (done[first], done[last])
            {
                let mut key: Vec<u32> = legs[first..=last].iter().map(|l| l.edge).collect();
                key.sort_unstable();
                inside
                    .entry(key)
                    .or_default()
                    .push((a.0, b.1, legs[first].dep, legs[last].arr, model.from_node(&legs[first]), train));
            }
            k = last + 1;
        }
    }
    for (section, mut list) in inside {
        list.sort_unstable();
        for (i, x) in list.iter().enumerate() {
            for y in list[i + 1..].iter().take_while(|y| y.0 < x.1) {
                if x.4 != y.4 && !(x.2 < y.3 && y.2 < x.3) {
                    bad.push(format!("單線區段 {section:?}：車 {} 與對向車 {} 同時在裡面", x.5, y.5));
                }
            }
        }
    }
}
