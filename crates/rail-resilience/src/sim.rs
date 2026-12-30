//! 延誤傳播。模型與假設見 MODEL.md。
//!
//! 每個「進入一條邊」是一個事件，照實際時間順序處理：同一條軌道照表定順序進入；「可超過」允許後車在可待避的節點
//! 越過誤點中的車，「快車優先」只讓對號快車越過誤點中的非快車。
//! 約束是同向跟車、單線對向會車、區間封閉／慢行、終點折返。任何班次不早開、不早到。
//! 每個間隔都取 min(標準間隔, 表定間隔)，所以沒有事故時延誤是 0——這是定義出來的，不代表資料驗證過。

use crate::net::{Leg, Network, Train};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// 參數（秒），全部是推估值
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// 同向跟車最小間隔
    pub follow: i32,
    /// 單線會車：對向車到達後多久才能進去
    pub meet: i32,
    /// 終點折返：間隔在這個範圍內的兩班同車種才接成同一組車
    pub turn_min: i32,
    /// 折返間隔的上限（秒）
    pub turn_max: i32,
    /// 停站最少停多久（表定比這短就照表定）
    pub dwell_floor: i32,
    /// 區間運轉的餘裕（表定時間的百分比），誤點時可以追回來
    pub margin: i32,
    /// 「可超過」：表定該走的時間過了這麼久還沒走，才算誤點、可以被越過
    pub late_after: i32,
    /// 「可超過」的敏感度檢查用：每個節點都當成可待避
    pub pass_anywhere: bool,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            follow: 180,
            meet: 60,
            turn_min: 600,
            turn_max: 7200,
            dwell_floor: 60,
            margin: 5,
            late_after: 60,
            pass_anywhere: false,
        }
    }
}

/// 事故的影響方式
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Effect {
    /// 這段時間不能進入這條邊（已經在裡面的不受影響）
    Closure,
    /// 這段時間裡在這條邊上的速度減半
    Slow,
}

/// 一起事故
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Incident {
    /// 受影響的邊
    pub edge: u32,
    /// 影響方式
    pub effect: Effect,
    /// 開始時刻（秒）
    pub start: i32,
    /// 持續多久（秒）
    pub duration: i32,
}

/// 排隊時誰先走。要加策略（截短折返、停駛、高鐵接駁）就在這裡加一種
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Strategy {
    /// 可超過（主要數字）：誤點中的車可以在可待避的節點被後車越過，單線的會車可以改到別的可待避節點
    Overtake,
    /// 完全不調度：嚴格照表定順序等（對照用；它不是延誤的上限）
    StrictOrder,
    /// 快車優先：對號快車可以越過前面誤點中的非快車
    ExpressFirst,
}

impl Strategy {
    fn rank(self, express: bool) -> u8 {
        u8::from(!(self == Self::ExpressFirst && express))
    }
}

/// 一段在佇列裡的位置
#[derive(Debug, Clone, Copy)]
struct Slot {
    train: u32,
    leg: u32,
}

/// 已經進去的一段；`max_dep`、`max_arr` 是到它為止的最大值，往回掃的時候可以提早停
#[derive(Debug, Clone, Copy)]
struct Entered {
    slot: Slot,
    dep: i32,
    arr: i32,
    max_dep: i32,
    max_arr: i32,
}

/// 一班車走過一個單線區段：第幾段到第幾段
#[derive(Debug, Clone, Copy)]
struct Traversal {
    train: u32,
    first: u32,
    last: u32,
}

/// 堆裡的一筆：（時間, 策略排序, 表定開車, 車, 號碼）
type Event = Reverse<(i32, u8, i32, u32, u32)>;

/// 事先算好、可以重複使用的部分
pub struct Model {
    params: Params,
    single: Vec<bool>,
    /// 每條邊的兩端
    ends: Vec<(u32, u32)>,
    /// 節點有沒有第二股道（超車、會車只能在這裡）
    passable: Vec<bool>,
    /// 單線區段：兩個可待避節點之間連著的單線邊是同一段，值是代表邊
    block: Vec<u32>,
    /// 每一段所在單線區段的第一段與最後一段（雙線＝自己）
    span: Vec<Vec<(u32, u32)>>,
    /// 每個單線區段（用代表邊當索引）有哪些車走過
    traversals: Vec<Vec<Traversal>>,
    express: Vec<bool>,
    legs: Vec<Vec<Leg>>,
    /// 同一條軌道（單線一條、雙線每方向一條）照表定順序的各段
    queues: Vec<Vec<Slot>>,
    /// 每一段在自己佇列裡的位置
    place: Vec<Vec<u32>>,
    /// 這班車接哪一班的車組
    previous: Vec<Option<u32>>,
}

/// 一次模擬的結果
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Outcome {
    /// 每班車終點晚幾秒
    pub terminal: Vec<i32>,
    /// 終點晚點的總和（秒）
    pub total: i64,
    /// 任一停靠站晚 1 分鐘以上的班次數
    pub affected: usize,
    /// 事故開始到最後一次「停靠站晚 1 分以上到達」的秒數
    pub recovery: i32,
    /// 為了解開互相等待而放棄順序的次數；正常是 0
    pub forced: usize,
}

const LATE: i32 = 60;

impl Model {
    /// 展開班表、建好模擬需要的索引
    pub fn new(net: &Network, trains: &[Train], params: Params) -> Self {
        let legs = net.expand(trains);
        let mut queues = vec![Vec::new(); net.edges.len() * 2];
        for (t, list) in legs.iter().enumerate() {
            for (k, leg) in list.iter().enumerate() {
                let single = net.edges[leg.edge as usize].single;
                let q = leg.edge as usize * 2 + usize::from(!single && !leg.forward);
                queues[q].push(Slot {
                    train: t as u32,
                    leg: k as u32,
                });
            }
        }
        let mut place: Vec<Vec<u32>> = legs.iter().map(|l| vec![0; l.len()]).collect();
        for q in &mut queues {
            q.sort_by_key(|s| {
                let l = &legs[s.train as usize][s.leg as usize];
                (l.dep, l.arr, s.train)
            });
            for (i, s) in q.iter().enumerate() {
                place[s.train as usize][s.leg as usize] = i as u32;
            }
        }
        let previous = turnarounds(trains, &legs, params);
        let passable = passing_nodes(net, &legs, params);
        let block = blocks(net, &passable);
        let mut traversals = vec![Vec::new(); net.edges.len()];
        let span = legs
            .iter()
            .enumerate()
            .map(|(t, list)| {
                let mut span: Vec<(u32, u32)> = (0..list.len() as u32).map(|k| (k, k)).collect();
                let mut first = 0;
                while first < list.len() {
                    let edge = list[first].edge as usize;
                    let mut last = first;
                    while net.edges[edge].single && list.get(last + 1).is_some_and(|l| block[l.edge as usize] == block[edge]) {
                        last += 1;
                    }
                    span[first..=last].fill((first as u32, last as u32));
                    if net.edges[edge].single {
                        traversals[block[edge] as usize].push(Traversal {
                            train: t as u32,
                            first: first as u32,
                            last: last as u32,
                        });
                    }
                    first = last + 1;
                }
                span
            })
            .collect();
        Self {
            params,
            single: net.edges.iter().map(|e| e.single).collect(),
            ends: net.edges.iter().map(|e| (e.a, e.b)).collect(),
            passable,
            block,
            span,
            traversals,
            express: trains.iter().map(|t| t.express).collect(),
            legs,
            queues,
            place,
            previous,
        }
    }

    /// 每班車展開後的每一段
    pub fn legs(&self) -> &[Vec<Leg>] {
        &self.legs
    }

    /// 每班車折返接續的前一班車
    pub fn previous(&self) -> &[Option<u32>] {
        &self.previous
    }

    /// 每個節點能不能待避
    pub fn passable(&self) -> &[bool] {
        &self.passable
    }

    /// 這一段是從哪個節點開出去的
    pub fn from_node(&self, leg: &Leg) -> u32 {
        let (a, b) = self.ends[leg.edge as usize];
        if leg.forward { a } else { b }
    }

    /// 這一段所在單線區段的第一段與最後一段（雙線＝自己）
    pub fn span(&self, train: usize, leg: usize) -> (usize, usize) {
        let (a, b) = self.span[train][leg];
        (a as usize, b as usize)
    }

    fn queue_of(&self, leg: &Leg) -> usize {
        leg.edge as usize * 2 + usize::from(!self.single[leg.edge as usize] && !leg.forward)
    }

    /// 照指定的事故與策略跑一次
    pub fn run(&self, incident: Option<Incident>, strategy: Strategy) -> Outcome {
        let mut run = Run::new(self, incident, strategy);
        let forced = run.go();
        run.outcome(forced)
    }

    /// 每班車每一段實際的（進入, 到達）時間，給物理約束的檢查用
    pub fn times(&self, incident: Option<Incident>, strategy: Strategy) -> Vec<Vec<Option<(i32, i32)>>> {
        let mut run = Run::new(self, incident, strategy);
        run.go();
        run.done
    }
}

/// 哪些節點可以待避（超車、會車）。沒有股道資料，下面是推估：
/// 有班次始發或終到、三個方向以上的分歧點、單線上沒有任何班次停靠的節點（號誌站）、
/// 表定上有車停著時另一班車也在場（同向；單線也算對向）
fn passing_nodes(net: &Network, legs: &[Vec<Leg>], p: Params) -> Vec<bool> {
    if p.pass_anywhere {
        return vec![true; net.nodes];
    }
    let mut degree = vec![0u32; net.nodes];
    let (mut any_single, mut all_single) = (vec![false; net.nodes], vec![true; net.nodes]);
    for e in &net.edges {
        for n in [e.a as usize, e.b as usize] {
            degree[n] += 1;
            any_single[n] |= e.single;
            all_single[n] &= e.single;
        }
    }
    let from = |l: &Leg| {
        let e = net.edges[l.edge as usize];
        if l.forward { e.a } else { e.b }
    };
    let to = |l: &Leg| {
        let e = net.edges[l.edge as usize];
        if l.forward { e.b } else { e.a }
    };
    let mut passable: Vec<bool> = degree.iter().map(|&d| d >= 3).collect();
    let mut stops = vec![false; net.nodes];
    // 每個節點的（到, 開, 從哪個方向來, 車）
    let mut visits = vec![Vec::new(); net.nodes];
    for (t, list) in legs.iter().enumerate() {
        let (Some(first), Some(last)) = (list.first(), list.last()) else { continue };
        passable[from(first) as usize] = true;
        passable[to(last) as usize] = true;
        for leg in list.iter().filter(|l| l.stop) {
            stops[to(leg) as usize] = true;
        }
        for pair in list.windows(2) {
            visits[to(&pair[0]) as usize].push((pair[0].arr, pair[1].dep, from(&pair[0]), t));
        }
    }
    for n in 0..net.nodes {
        passable[n] |= degree[n] > 0 && all_single[n] && !stops[n];
        if passable[n] {
            continue;
        }
        visits[n].sort_unstable();
        let list = &visits[n];
        passable[n] = list.iter().any(|a| {
            let start = list.partition_point(|b| b.0 < a.0);
            list[start..]
                .iter()
                .take_while(|b| b.0 < a.1)
                .any(|b| b.3 != a.3 && (b.2 == a.2 || any_single[n]))
        });
    }
    passable
}

/// 把不能待避的節點兩邊的單線邊併成同一個區段，回傳每條邊的代表邊
fn blocks(net: &Network, passable: &[bool]) -> Vec<u32> {
    fn find(parent: &mut [u32], mut x: u32) -> u32 {
        while parent[x as usize] != x {
            parent[x as usize] = parent[parent[x as usize] as usize];
            x = parent[x as usize];
        }
        x
    }
    let mut at = vec![Vec::new(); net.nodes];
    for (i, e) in net.edges.iter().enumerate() {
        at[e.a as usize].push(i);
        at[e.b as usize].push(i);
    }
    let mut parent: Vec<u32> = (0..net.edges.len() as u32).collect();
    for (n, edges) in at.iter().enumerate() {
        if let [a, b] = edges[..]
            && !passable[n]
            && net.edges[a].single
            && net.edges[b].single
        {
            let (x, y) = (find(&mut parent, a as u32), find(&mut parent, b as u32));
            parent[x.max(y) as usize] = x.min(y);
        }
    }
    (0..net.edges.len() as u32).map(|e| find(&mut parent, e)).collect()
}

/// 同一個終點、同車種：先到的接先開的（FIFO）。回傳每班車接的是哪一班
pub fn turnarounds(trains: &[Train], legs: &[Vec<Leg>], p: Params) -> Vec<Option<u32>> {
    // （時間, 是出發嗎, 車）；同一秒先處理到達
    let mut events: Vec<(i32, bool, u32)> = Vec::new();
    for (i, t) in trains.iter().enumerate() {
        if let (false, Some(a), Some(b)) = (legs[i].is_empty(), t.stops.first(), t.stops.last()) {
            events.push((a.dep, true, i as u32));
            events.push((b.arr + p.turn_min, false, i as u32));
        }
    }
    events.sort_unstable();
    let mut waiting = std::collections::HashMap::<(u32, u32), std::collections::VecDeque<u32>>::new();
    let mut previous = vec![None; trains.len()];
    for (time, departs, i) in events {
        let t = &trains[i as usize];
        let (Some(a), Some(b)) = (t.stops.first(), t.stops.last()) else { continue };
        if !departs {
            waiting.entry((b.node, t.class)).or_default().push_back(i);
        } else if let Some(queue) = waiting.get_mut(&(a.node, t.class)) {
            while let Some(&j) = queue.front() {
                queue.pop_front();
                let arrived = trains[j as usize].stops.last().map_or(0, |s| s.arr);
                if time - arrived <= p.turn_max {
                    previous[i as usize] = Some(j);
                    break;
                }
            }
        }
    }
    previous
}

struct Run<'a> {
    m: &'a Model,
    incident: Option<Incident>,
    strategy: Strategy,
    /// 每一段實際的進入、到達時間（還沒走＝None）
    done: Vec<Vec<Option<(i32, i32)>>>,
    next: Vec<u32>,
    /// 每個佇列裡第一個還沒進去的位置
    head: Vec<usize>,
    /// 已經進去的各段（照進去的順序）
    entered: Vec<Vec<Entered>>,
    heap: BinaryHeap<Event>,
    ready: Vec<i32>,
    /// 堆裡同一班車只有最新號碼的那一筆有效
    token: Vec<u32>,
    /// 上次輪到它時沒能走（還在等前面的車、股道或區段）
    held: Vec<bool>,
    /// 「可超過」用：正在（或即將到）起點節點、等著進這個佇列的車
    standing: Vec<Vec<u32>>,
    /// 等某個佇列（「可超過」的單線是整個區段）有人進去
    blocked: Vec<Vec<u32>>,
    /// 等某班車跑完（折返）
    followers: Vec<Vec<u32>>,
}

impl<'a> Run<'a> {
    fn new(m: &'a Model, incident: Option<Incident>, strategy: Strategy) -> Self {
        let n = m.legs.len();
        Self {
            m,
            incident,
            strategy,
            done: m.legs.iter().map(|l| vec![None; l.len()]).collect(),
            next: vec![0; n],
            head: vec![0; m.queues.len()],
            entered: vec![Vec::new(); m.queues.len()],
            heap: BinaryHeap::with_capacity(n),
            ready: vec![0; n],
            token: vec![0; n],
            held: vec![false; n],
            standing: vec![Vec::new(); m.queues.len()],
            blocked: vec![Vec::new(); m.queues.len()],
            followers: vec![Vec::new(); n],
        }
    }

    fn push(&mut self, train: u32, ready: i32) {
        let t = train as usize;
        self.ready[t] = ready;
        self.held[t] = false;
        self.token[t] += 1;
        self.schedule(train, ready);
    }

    /// 在 `at` 再看一次（不改 `ready`；中間被別的事件叫醒過，這一筆就作廢）
    fn schedule(&mut self, train: u32, at: i32) {
        let t = train as usize;
        let leg = &self.m.legs[t][self.next[t] as usize];
        self.heap
            .push(Reverse((at, self.strategy.rank(self.m.express[t]), leg.dep, train, self.token[t])));
    }

    /// 這班車的第 `k` 段是不是在一個跟車間隔內就走得了；是的話回傳該再看一次的時間
    fn leaving_soon(&self, t: usize, k: usize, now: i32) -> Option<i32> {
        let soon = self.next[t] as usize == k && self.token[t] > 0 && self.ready[t] <= now + self.m.params.follow;
        soon.then(|| self.ready[t].max(now + 1))
    }

    /// 在哪裡排隊等
    fn waiting_room(&self, q: usize) -> usize {
        let edge = q / 2;
        if self.strategy == Strategy::Overtake && self.m.single[edge] {
            self.m.block[edge] as usize * 2
        } else {
            q
        }
    }

    /// 輪不輪得到它走。`Err` 是要等；裡面有時間表示到那時再看一次，沒有就等前面有人動
    fn may_enter(&self, q: usize, pos: usize, train: usize, now: i32) -> Result<(), Option<i32>> {
        if self.strategy == Strategy::Overtake {
            return self.may_overtake(q, pos, train, now);
        }
        let express = self.strategy == Strategy::ExpressFirst && self.m.express[train];
        let clear = self.m.queues[q][self.head[q].min(pos)..pos].iter().all(|s| {
            let (t, k) = (s.train as usize, s.leg as usize);
            self.done[t][k].is_some() || (self.m.legs[t][k].dep < now && express && !self.m.express[t])
        });
        if clear { Ok(()) } else { Err(None) }
    }

    /// 「可超過」的順序規則（寫在 MODEL.md）
    fn may_overtake(&self, q: usize, pos: usize, train: usize, now: i32) -> Result<(), Option<i32>> {
        let m = self.m;
        let k = self.next[train] as usize;
        let leg = &m.legs[train][k];
        // 只有一股道的節點：先到的先走；`Some` 是自己到這個節點的時間
        let narrow = (k > 0 && !m.passable[m.from_node(leg) as usize]).then(|| self.done[train][k - 1].map_or(now, |d| d.1));
        let arrived = |t: usize| {
            let k = self.next[t] as usize;
            if k == 0 { None } else { self.done[t][k - 1].map(|d| d.1) }
        };
        if let Some(mine) = narrow
            && self.standing[q].iter().any(|&g| {
                let g = g as usize;
                g != train && m.legs[g][self.next[g] as usize].forward == leg.forward && arrived(g).is_some_and(|a| a < mine)
            })
        {
            return Err(None);
        }
        for s in &m.queues[q][self.head[q].min(pos)..pos] {
            let (t, j) = (s.train as usize, s.leg as usize);
            let other = &m.legs[t][j];
            if self.done[t][j].is_some() || other.forward != leg.forward {
                continue;
            }
            // 它排在我後面到這個單股道節點，越不過我
            if let Some(mine) = narrow
                && self.next[t] as usize == j
                && arrived(t).is_some_and(|a| a <= now && a > mine)
            {
                continue;
            }
            let late = other.dep + m.params.late_after;
            if now < late {
                return Err(Some(late));
            }
            // 誤點了但馬上就能走：讓它先走，不然班距比跟車間隔密的後車會讓它永遠輪不到
            if !self.held[t]
                && let Some(at) = self.leaving_soon(t, j, now)
            {
                return Err(Some(at));
            }
        }
        if !m.single[leg.edge as usize] || m.span(train, k).0 != k {
            return Ok(());
        }
        // 單線區段的入口：裡面有對向車就不能進；表定在我前面的對向車要誤點了才能搶在它前面
        let entry = m.from_node(leg);
        let exit_planned = m.legs[train][m.span(train, k).1].arr;
        for x in &m.traversals[m.block[leg.edge as usize] as usize] {
            let (t, first, last) = (x.train as usize, x.first as usize, x.last as usize);
            let (head, tail) = (&m.legs[t][first], &m.legs[t][last]);
            if t == train || self.done[t][last].is_some() || m.from_node(head) == entry {
                continue;
            }
            // 表定就同時在區段裡（插值誤差或沒認出的待避點）：照表定容許
            if head.dep < exit_planned && leg.dep < tail.arr {
                continue;
            }
            if self.done[t][first].is_some() {
                return Err(None);
            }
            if tail.arr <= leg.dep {
                let late = head.dep + m.params.late_after;
                if now < late {
                    return Err(Some(late));
                }
                // 這裡不看 held：它常常就是在等區段裡的同向車出來。它已經在等的話不用定時看（有人進去就會叫醒）
                if let Some(at) = self.leaving_soon(t, first, now) {
                    return Err((!self.held[t]).then_some(at));
                }
            }
        }
        Ok(())
    }

    /// 照已經在裡面的車與事故，最早什麼時候能進去
    fn earliest(&self, q: usize, train: usize, leg: &Leg, from: i32) -> i32 {
        let (m, p) = (self.m, self.m.params);
        let pos = m.place[train][self.next[train] as usize];
        let mut t = from;
        for e in self.entered[q].iter().rev() {
            // 間隔最多就是標準值：更早進去的都不可能再卡住
            if e.max_dep + p.follow <= t && e.max_arr + p.meet <= t {
                break;
            }
            let (o, k) = (e.slot.train as usize, e.slot.leg as usize);
            let other = &m.legs[o][k];
            if other.forward == leg.forward {
                let planned = leg.dep - other.dep;
                t = t.max(e.dep + if planned >= 0 { planned.min(p.follow) } else { p.follow });
            } else {
                // 表定就重疊的（插值誤差）容許同樣的重疊
                let gap = if m.place[o][k] < pos { (leg.dep - other.arr).min(p.meet) } else { p.meet };
                t = t.max(e.arr + gap);
            }
        }
        match self.incident {
            Some(i) if i.effect == Effect::Closure && i.edge == leg.edge && t >= i.start && t < i.start + i.duration => i.start + i.duration,
            _ => t,
        }
    }

    /// 進去之後什麼時候到
    fn arrival(&self, q: usize, train: usize, leg: &Leg, t: i32) -> i32 {
        let (m, p) = (self.m, self.m.params);
        let fastest = (i64::from(leg.arr - leg.dep) * i64::from(100 - p.margin) / 100) as i32;
        let run = match self.incident {
            Some(i) if i.effect == Effect::Slow && i.edge == leg.edge && t >= i.start => {
                let end = i.start + i.duration;
                if t >= end {
                    fastest
                } else if t + 2 * fastest <= end {
                    2 * fastest
                } else {
                    // 半速走到事故結束，剩下的全速
                    end - t + fastest - (end - t) / 2
                }
            }
            _ => fastest,
        };
        let mut arr = leg.arr.max(t + run);
        for e in self.entered[q].iter().rev() {
            if e.max_arr + p.follow <= arr {
                break;
            }
            let (o, k) = (e.slot.train as usize, e.slot.leg as usize);
            let other = &m.legs[o][k];
            if other.forward != leg.forward || o == train {
                continue;
            }
            let planned = leg.arr - other.arr;
            // `planned` 是負的＝表定就在邊中間互換（插值誤差）：最多照樣提早這麼多，不能更多
            arr = arr.max(e.arr + if leg.dep < other.dep { p.follow } else { planned.min(p.follow) });
        }
        arr
    }

    fn enter(&mut self, train: u32, t: i32) {
        let m = self.m;
        let tr = train as usize;
        let k = self.next[tr] as usize;
        let leg = m.legs[tr][k];
        let q = m.queue_of(&leg);
        let arr = self.arrival(q, tr, &leg, t);
        self.done[tr][k] = Some((t, arr));
        let (max_dep, max_arr) = self.entered[q].last().map_or((t, arr), |e| (e.max_dep.max(t), e.max_arr.max(arr)));
        self.entered[q].push(Entered {
            slot: Slot { train, leg: k as u32 },
            dep: t,
            arr,
            max_dep,
            max_arr,
        });
        self.standing[q].retain(|&x| x != train);
        while let Some(s) = m.queues[q].get(self.head[q]) {
            if self.done[s.train as usize][s.leg as usize].is_none() {
                break;
            }
            self.head[q] += 1;
        }
        let room = self.waiting_room(q);
        for waiter in std::mem::take(&mut self.blocked[room]) {
            let r = self.ready[waiter as usize].max(t);
            self.push(waiter, r);
        }
        self.next[tr] += 1;
        match m.legs[tr].get(k + 1) {
            Some(after) => {
                self.standing[m.queue_of(after)].push(train);
                self.push(train, after.dep.max(arr + leg.dwell.min(m.params.dwell_floor)));
            }
            None => {
                for f in std::mem::take(&mut self.followers[tr]) {
                    let first = m.legs[f as usize][0].dep;
                    self.push(f, first.max(arr + m.params.turn_min));
                }
            }
        }
    }

    /// 跑完一天，回傳硬放行次數
    fn go(&mut self) -> usize {
        let m = self.m;
        for (t, legs) in m.legs.iter().enumerate() {
            let Some(first) = legs.first() else { continue };
            match m.previous[t] {
                Some(p) => self.followers[p as usize].push(t as u32),
                None => self.push(t as u32, first.dep),
            }
        }
        let mut forced = 0;
        loop {
            while let Some(Reverse((now, _, _, train, token))) = self.heap.pop() {
                let t = train as usize;
                if token != self.token[t] {
                    continue;
                }
                let k = self.next[t] as usize;
                let leg = m.legs[t][k];
                let q = m.queue_of(&leg);
                let room = self.waiting_room(q);
                // 定時叫醒的那一筆：它還在等候名單裡
                self.blocked[room].retain(|&x| x != train);
                if let Err(again) = self.may_enter(q, m.place[t][k] as usize, t, now) {
                    self.held[t] = true;
                    self.blocked[room].push(train);
                    if let Some(at) = again {
                        self.schedule(train, at);
                    }
                    continue;
                }
                let at = self.earliest(q, t, &leg, now);
                if at > now {
                    self.push(train, at);
                } else {
                    self.enter(train, now);
                }
            }
            // 還有人卡在佇列裡＝互相等待：放最早準備好的那班先走
            let stuck = self
                .blocked
                .iter()
                .enumerate()
                .flat_map(|(q, v)| v.iter().map(move |&t| (q, t)))
                .min_by_key(|&(_, t)| (self.ready[t as usize], t));
            let Some((room, train)) = stuck else { break };
            self.blocked[room].retain(|&x| x != train);
            forced += 1;
            let leg = m.legs[train as usize][self.next[train as usize] as usize];
            let q = m.queue_of(&leg);
            let at = self.earliest(q, train as usize, &leg, self.ready[train as usize]);
            self.enter(train, at);
        }
        forced
    }

    fn outcome(&self, forced: usize) -> Outcome {
        let start = self.incident.map_or(0, |i| i.start);
        let (mut total, mut affected, mut last) = (0i64, 0usize, start);
        let terminal = self
            .m
            .legs
            .iter()
            .zip(&self.done)
            .map(|(legs, done)| {
                let mut late = false;
                let mut end = 0;
                for (leg, at) in legs.iter().zip(done) {
                    let Some((_, arr)) = *at else { continue };
                    end = arr - leg.arr;
                    if leg.stop && end >= LATE {
                        late = true;
                        last = last.max(arr);
                    }
                }
                affected += usize::from(late);
                total += i64::from(end);
                end
            })
            .collect();
        Outcome {
            terminal,
            total,
            affected,
            recovery: last - start,
            forced,
        }
    }
}

// 放在檔案最後、只在原生指令編：wasm 裡的 panic 位置帶行號，插在中間會讓 .wasm 跟著變

/// 每班車每一段實際的（進入, 到達）時間
#[cfg(feature = "cli")]
pub type AllTimes = Vec<Vec<Option<(i32, i32)>>>;

#[cfg(feature = "cli")]
impl Model {
    /// `run` 跟 `times` 一次拿到，兩個都要的時候不用重算
    pub fn run_with_times(&self, incident: Option<Incident>, strategy: Strategy) -> (Outcome, AllTimes) {
        let mut run = Run::new(self, incident, strategy);
        let forced = run.go();
        (run.outcome(forced), run.done)
    }
}
