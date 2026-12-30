//! 給瀏覽器的班表檔。格式：
//! 4 位元組小端序的 JSON 長度｜車站 JSON（頁面自己讀站名與座標，WASM 跳過）｜變長整數串。
//!
//! 變長整數串：站數｜每站 `change`｜步行邊（起、訖、時間）｜停靠模式（運具、站數、每站的編號差）
//! ｜行車模式（停靠模式、每段的行車、停站）｜班次（行車模式的差、發車時刻的差、車次）。時間單位是 30 秒。
//! 停靠與行車模式各只存一次：捷運一天幾百班，多半只差發車時刻。

use crate::net::{DAY, Graph, Station, Stop, Trip, Walk};
use std::collections::BTreeMap;

/// 時間的最小單位（秒）。台鐵時刻表精確到半分鐘
pub const TICK: i32 = 30;
/// 第一個數字：格式版本
const FORMAT: u32 = 1;

/// `decode` 收的上限。超過就當成壞檔。
/// 站數：步行邊補成閉包最多是站數的平方
pub const MAX_STATIONS: usize = 5_000;
/// 展開後所有班次的停靠數總和：很多班次共用一個很長的停靠模式時，幾百 KB 可以展開成幾十億筆
pub const MAX_STOPS: usize = 2_000_000;
/// 到、開時刻（秒，30 天）。轉乘與步行時間另外限一天。再大的話後面相加會溢位
pub const MAX_TIME: i32 = 30 * DAY;

struct Out(Vec<u8>);
impl Out {
    fn u(&mut self, mut v: u32) {
        while v >= 0x80 {
            self.0.push(v as u8 | 0x80);
            v >>= 7;
        }
        self.0.push(v as u8);
    }
    fn i(&mut self, v: i32) {
        self.u(((v << 1) ^ (v >> 31)) as u32);
    }
}

fn ticks(seconds: i32) -> Result<u32, String> {
    if seconds < 0 || seconds % TICK != 0 {
        return Err(format!("{seconds} 秒不是 {TICK} 秒的倍數"));
    }
    Ok((seconds / TICK) as u32)
}

fn quote(s: &str) -> String {
    format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""))
}

/// # Errors
/// 時間不是 30 秒的倍數，或班次的時間倒退
pub fn encode(g: &Graph) -> Result<Vec<u8>, String> {
    let rows: Vec<String> = g.stations.iter().map(|s| format!("[{},{},{},{:.5},{:.5}]", s.system, quote(&s.code), quote(&s.zh), s.lon, s.lat)).collect();
    let json = format!("[{}]", rows.join(","));
    let mut out = Out((json.len() as u32).to_le_bytes().to_vec());
    out.0.extend(json.as_bytes());

    out.u(FORMAT);
    out.u(g.stations.len() as u32);
    for s in &g.stations {
        out.u(ticks(s.change)?);
    }
    out.u(g.walks.len() as u32);
    for w in &g.walks {
        out.u(w.from);
        out.u(w.to);
        out.u(ticks(w.seconds)?);
    }
    let mut patterns: BTreeMap<(u8, Vec<u32>), u32> = BTreeMap::new();
    let mut profiles: BTreeMap<(u32, Vec<u32>), u32> = BTreeMap::new();
    for t in &g.trips {
        let len = patterns.len() as u32;
        patterns.entry((t.system, t.stops.iter().map(|s| s.station).collect())).or_insert(len);
    }
    // 照內容排序再編號：相近的模式排在一起，壓縮比較小
    for (i, v) in patterns.values_mut().enumerate() {
        *v = i as u32;
    }
    let profile = |t: &Trip| -> Result<(u32, Vec<u32>), String> {
        let pattern = patterns[&(t.system, t.stops.iter().map(|s| s.station).collect::<Vec<_>>())];
        let mut legs = Vec::new();
        for w in t.stops.windows(2) {
            legs.push(ticks(w[1].arr - w[0].dep)?);
            legs.push(ticks(w[1].dep - w[1].arr)?);
        }
        Ok((pattern, legs))
    };
    for t in &g.trips {
        profiles.insert(profile(t)?, 0);
    }
    for (i, v) in profiles.values_mut().enumerate() {
        *v = i as u32;
    }
    out.u(patterns.len() as u32);
    for (system, stops) in patterns.keys() {
        out.u(u32::from(*system));
        out.u(stops.len() as u32);
        let mut last = 0;
        for &s in stops {
            out.i(s as i32 - last);
            last = s as i32;
        }
    }
    out.u(profiles.len() as u32);
    let mut last = 0;
    for (pattern, legs) in profiles.keys() {
        out.u(pattern - last);
        last = *pattern;
        for &x in legs {
            out.u(x);
        }
    }
    let mut trips = Vec::new();
    for t in &g.trips {
        trips.push((profiles[&profile(t)?], ticks(t.stops[0].dep)?, &t.no));
    }
    trips.sort_unstable();
    out.u(trips.len() as u32);
    let (mut a, mut b) = (0, 0);
    for (p, start, no) in trips {
        out.u(p - a);
        out.i(start as i32 - if p == a { b } else { 0 });
        (a, b) = (p, start as i32);
        out.u(no.len() as u32);
        out.0.extend(no.as_bytes());
    }
    Ok(out.0)
}

struct In<'a>(&'a [u8]);
impl In<'_> {
    fn u(&mut self) -> Option<u32> {
        let mut v = 0;
        for shift in (0..35).step_by(7) {
            let (&b, rest) = self.0.split_first()?;
            self.0 = rest;
            // 第五個位元組只剩 4 位元放得下
            if shift == 28 && b > 0x0f {
                return None;
            }
            v |= u32::from(b & 0x7f) << shift;
            if b < 0x80 {
                return Some(v);
            }
        }
        None
    }
    fn i(&mut self) -> Option<i32> {
        let v = self.u()?;
        Some((v >> 1) as i32 ^ -((v & 1) as i32))
    }
    /// 個數：不可能比剩下的位元組多
    fn len(&mut self) -> Option<usize> {
        let n = self.u()? as usize;
        (n <= self.0.len()).then_some(n)
    }
    fn time(&mut self) -> Option<i32> {
        i32::try_from(self.u()?).ok()?.checked_mul(TICK)
    }
}

/// 讀回班表。車站只有 `change`（站名、座標在 JSON 裡，由頁面讀）；第一站的到站時刻當成等於發車。
/// 格式不對或超過上面的上限回 None
#[must_use]
pub fn decode(bytes: &[u8]) -> Option<Graph> {
    let (head, rest) = bytes.split_first_chunk::<4>()?;
    let mut r = In(rest.get(u32::from_le_bytes(*head) as usize..)?);
    if r.u()? != FORMAT {
        return None;
    }
    let n = r.len().filter(|&n| n <= MAX_STATIONS)?;
    let known = |s: u32| ((s as usize) < n).then_some(s);
    let mut g = Graph::default();
    for _ in 0..n {
        let change = r.time().filter(|&s| s <= DAY)?;
        g.stations.push(Station { system: 0, code: String::new(), zh: String::new(), lon: 0.0, lat: 0.0, place: crate::net::Place::Exact, change });
    }
    for _ in 0..r.len()? {
        g.walks.push(Walk { from: known(r.u()?)?, to: known(r.u()?)?, seconds: r.time().filter(|&s| s <= DAY)? });
    }
    let mut patterns = Vec::new();
    for _ in 0..r.len()? {
        // 查詢的運具遮罩是 32 位元
        let system = u8::try_from(r.u()?).ok().filter(|&s| s < 32)?;
        let mut last = 0i32;
        let mut stops = Vec::new();
        for _ in 0..r.len()? {
            last = last.checked_add(r.i()?)?;
            stops.push(known(u32::try_from(last).ok()?)?);
        }
        if stops.len() < 2 {
            return None;
        }
        patterns.push((system, stops));
    }
    let mut profiles = Vec::new();
    let mut last = 0usize;
    for _ in 0..r.len()? {
        last = last.checked_add(r.u()? as usize)?;
        let legs = (0..(patterns.get(last)?.1.len() - 1) * 2).map(|_| r.time()).collect::<Option<Vec<_>>>()?;
        profiles.push((last, legs));
    }
    let (mut a, mut b) = (0usize, 0i32);
    let mut total = 0usize;
    for _ in 0..r.len()? {
        let step = r.u()? as usize;
        a = a.checked_add(step)?;
        b = if step == 0 { b } else { 0 }.checked_add(r.i()?)?;
        let len = r.len()?;
        let (no, rest) = r.0.split_at_checked(len)?;
        r.0 = rest;
        let (pattern, legs) = profiles.get(a)?;
        let (system, stops) = &patterns[*pattern];
        total = total.checked_add(stops.len()).filter(|&t| t <= MAX_STOPS)?;
        let mut now = b.checked_mul(TICK).filter(|t| (-MAX_TIME..=MAX_TIME).contains(t))?;
        let mut list = vec![Stop { station: stops[0], arr: now, dep: now }];
        for (&station, leg) in stops[1..].iter().zip(legs.as_chunks::<2>().0) {
            let arr = now.checked_add(leg[0])?;
            now = arr.checked_add(leg[1]).filter(|&t| t <= MAX_TIME)?;
            list.push(Stop { station, arr, dep: now });
        }
        g.trips.push(Trip { system: *system, no: String::from_utf8(no.to_vec()).ok()?, stops: list });
    }
    r.0.is_empty().then_some(g)
}
