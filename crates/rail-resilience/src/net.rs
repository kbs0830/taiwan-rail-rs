//! 路網與班表的資料型別，和「只有停靠站的班表 → 沿路每一段都有時刻」的展開（照 features/tra/lib/crossing.ts 的 expandTrain）。
//! 時間一律是秒（整數），從班表日 0 點起算。通過站時刻是照里程比例插值的推估值。

use std::collections::{BinaryHeap, HashMap};

/// 邊的種類：山海線用來擋掉不會走的那一條
pub const MOUNTAIN: u8 = 1;
/// `Edge::kind`：海線
pub const COAST: u8 = 2;
/// `Edge::kind`：成追線
pub const CHENGZHUI: u8 = 3;

/// 路網的一條邊（相鄰兩節點之間的軌道）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Edge {
    /// 一端的節點
    pub a: u32,
    /// 另一端的節點
    pub b: u32,
    /// 長度（公尺）
    pub metres: u32,
    /// 種類：0 一般，其他見 `MOUNTAIN` 等常數
    pub kind: u8,
    /// 是否單線
    pub single: bool,
}

/// 路網
#[derive(Debug, Clone, Default)]
pub struct Network {
    /// 節點數，節點編號 0 起
    pub nodes: usize,
    /// 全部的邊
    pub edges: Vec<Edge>,
}

/// 表定停靠
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stop {
    /// 停靠的節點
    pub node: u32,
    /// 表定到達（秒）
    pub arr: i32,
    /// 表定開出（秒）
    pub dep: i32,
}

/// 一班列車
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Train {
    /// 車種代碼；折返只接同一個代碼
    pub class: u32,
    /// 對號快車（快車優先策略用）
    pub express: bool,
    /// 時刻表的 Line：1 山線、2 海線
    pub line: u8,
    /// 依行駛順序的表定停靠
    pub stops: Vec<Stop>,
}

/// 一班車在一條邊上的一段
#[derive(Debug, Clone, Copy)]
pub struct Leg {
    /// 走的是 `Network::edges` 的第幾條邊
    pub edge: u32,
    /// 從 a 端開往 b 端
    pub forward: bool,
    /// 進入時的表定時刻（秒）
    pub dep: i32,
    /// 離開時的表定時刻（秒）
    pub arr: i32,
    /// 到了之後表定停多久（通過＝0）
    pub dwell: i32,
    /// 到達端是表定停靠站
    pub stop: bool,
}

type Adjacency = Vec<Vec<(u32, u32)>>;

impl Network {
    fn adjacency(&self) -> Adjacency {
        let mut adj = vec![Vec::new(); self.nodes];
        for (i, e) in self.edges.iter().enumerate() {
            adj[e.a as usize].push((e.b, i as u32));
            adj[e.b as usize].push((e.a, i as u32));
        }
        adj
    }

    /// 最短里程路徑上的邊（依行駛順序）；走不通回 None
    fn path(&self, adj: &Adjacency, from: u32, to: u32, line: u8) -> Option<Vec<u32>> {
        let blocked = |kind: u8| match line {
            1 => kind == COAST || kind == CHENGZHUI,
            2 => kind == MOUNTAIN || kind == CHENGZHUI,
            _ => false,
        };
        let mut best = vec![(u32::MAX, u32::MAX); self.nodes]; // （距離, 進來的邊）
        let mut heap = BinaryHeap::from([std::cmp::Reverse((0u32, from))]);
        best[from as usize].0 = 0;
        while let Some(std::cmp::Reverse((d, u))) = heap.pop() {
            if u == to {
                break;
            }
            if d > best[u as usize].0 {
                continue;
            }
            for &(v, e) in &adj[u as usize] {
                let edge = self.edges[e as usize];
                let nd = d + edge.metres;
                if !blocked(edge.kind) && nd < best[v as usize].0 {
                    best[v as usize] = (nd, e);
                    heap.push(std::cmp::Reverse((nd, v)));
                }
            }
        }
        let mut out = Vec::new();
        let mut at = to;
        while at != from {
            let e = best[at as usize].1;
            if e == u32::MAX {
                return None;
            }
            out.push(e);
            let edge = self.edges[e as usize];
            at = if edge.a == at { edge.b } else { edge.a };
        }
        out.reverse();
        Some(out)
    }

    /// 每班車的每一段；有任兩個停靠站走不通的班次回傳空陣列（不納入）
    pub fn expand(&self, trains: &[Train]) -> Vec<Vec<Leg>> {
        let adj = self.adjacency();
        let mut cache: HashMap<(u32, u32, u8), Option<Vec<u32>>> = HashMap::new();
        trains
            .iter()
            .map(|t| {
                let mut legs: Vec<Leg> = Vec::new();
                let Some(first) = t.stops.first() else { return legs };
                let (mut at, mut left) = (first.node, first.dep);
                for s in &t.stops[1..] {
                    if s.node == at {
                        continue;
                    }
                    let path = cache.entry((at, s.node, t.line)).or_insert_with(|| self.path(&adj, at, s.node, t.line));
                    let Some(path) = path else { return Vec::new() };
                    let total: i64 = path.iter().map(|&e| i64::from(self.edges[e as usize].metres)).sum();
                    let arrive = s.arr.max(left);
                    let (mut run, mut node, mut dep) = (0i64, at, left);
                    for (k, &e) in path.iter().enumerate() {
                        let edge = self.edges[e as usize];
                        run += i64::from(edge.metres);
                        let last = k + 1 == path.len();
                        let arr = if last || total == 0 {
                            arrive
                        } else {
                            left + (i64::from(arrive - left) * run / total) as i32
                        };
                        let leave = if last { s.dep.max(arrive) } else { arr };
                        legs.push(Leg {
                            edge: e,
                            forward: edge.a == node,
                            dep,
                            arr,
                            dwell: leave - arr,
                            stop: last,
                        });
                        node = if edge.a == node { edge.b } else { edge.a };
                        dep = leave;
                    }
                    (at, left) = (s.node, s.dep.max(arrive));
                }
                legs
            })
            .collect()
    }
}
