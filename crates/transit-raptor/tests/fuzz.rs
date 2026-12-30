//! 二進位解碼的強韌性：截斷、長度欄位過大、亂碼都只能回 `None`（或一份有界的資料），不 panic、不配置超大記憶體。
//! 固定種子，每次跑的輸入都一樣；覆蓋引導的版本在倉庫根目錄的 `fuzz/`。整個檔只有一個測試，配置量才量得準。
#![allow(unsafe_code)]

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::SeqCst};

use transit_raptor::DAYS;
use transit_raptor::net::{DAY, Graph, Place, Station, Stop, Trip, Walk};
use transit_raptor::raptor::{Search, Timetable};
use transit_raptor::wire;

/// 記住最高配置量，確認惡意長度欄位不會換來超大的記憶體
struct Peak;
static LIVE: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Peak {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let now = LIVE.fetch_add(layout.size(), SeqCst) + layout.size();
        PEAK.fetch_max(now, SeqCst);
        // 超過上限就當成配置失敗（測試直接中止），不要真的把記憶體吃光
        if now > 1 << 30 {
            return std::ptr::null_mut();
        }
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        LIVE.fetch_sub(layout.size(), SeqCst);
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: Peak = Peak;

/// 跑 `f` 的期間多配置了幾個位元組（最高點）
fn peak_of<T>(f: impl FnOnce() -> T) -> (T, usize) {
    let before = LIVE.load(SeqCst);
    PEAK.store(before, SeqCst);
    let out = f();
    (out, PEAK.load(SeqCst).saturating_sub(before))
}

/// 固定種子的 xorshift
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

const LIMIT: usize = 16 << 20;

fn sample() -> Vec<u8> {
    let stations =
        (0..4).map(|i| Station { system: 0, code: i.to_string(), zh: String::new(), lon: 121.0, lat: 24.0, place: Place::Exact, change: 60 }).collect();
    let trips = (0..3)
        .map(|n| Trip {
            system: 0,
            no: n.to_string(),
            stops: (0..4).map(|k| Stop { station: k, arr: n * 600 + k as i32 * 300, dep: n * 600 + k as i32 * 300 }).collect(),
        })
        .collect();
    let walks = vec![Walk { from: 0, to: 3, seconds: 600 }];
    wire::encode(&Graph { stations, trips, walks }).expect("範例可以編碼")
}

/// 解得出來的就真的拿去建索引、查一次：接受的資料不能讓後面爆掉
fn feed(data: &[u8], limit: usize) -> bool {
    let (ok, peak) = peak_of(|| {
        let Some(graph) = wire::decode(data) else { return false };
        let table = Timetable::new(&graph, &DAYS);
        if table.stations() > 0 {
            Search::default().run(&table, 0, DAY - 1, u32::MAX);
        }
        true
    });
    assert!(peak < limit, "配置了 {peak} 位元組（輸入 {} 位元組）", data.len());
    ok
}

fn var(out: &mut Vec<u8>, mut v: u32) {
    while v >= 0x80 {
        out.push(v as u8 | 0x80);
        v >>= 7;
    }
    out.push(v as u8);
}

/// 空的車站 JSON 之後接一串變長整數
fn raw(numbers: &[u32]) -> Vec<u8> {
    let mut out = vec![0; 4];
    for &n in numbers {
        var(&mut out, n);
    }
    out
}

/// 小小的輸入宣告很多班次共用一個很長的停靠模式：展開後是「班次 × 停靠數」
fn amplified() -> Vec<u8> {
    let (stops, trips) = (20_000, 20_000);
    let mut numbers = vec![1, 2, 0, 0, 0, 1, 0, stops];
    numbers.extend((0..stops).map(|i| {
        if i == 0 {
            0
        } else if i % 2 == 1 {
            2
        } else {
            1
        }
    }));
    numbers.extend([1, 0]);
    numbers.extend(std::iter::repeat_n(0, (stops as usize - 1) * 2));
    numbers.push(trips);
    numbers.extend(std::iter::repeat_n(0, trips as usize * 3));
    raw(&numbers)
}

#[test]
fn hostile_buffers_are_rejected() {
    let good = sample();
    assert!(feed(&good, LIMIT));
    for len in 0..good.len() {
        assert!(!feed(&good[..len], LIMIT), "截到 {len}");
    }
    assert!(!feed(&[good.as_slice(), &[0]].concat(), LIMIT));
    // JSON 長度、站數、步行邊數、模式數過大
    assert!(!feed(&u32::MAX.to_le_bytes(), LIMIT));
    for data in [raw(&[1, u32::MAX]), raw(&[1, 0, u32::MAX]), raw(&[1, 0, 0, u32::MAX]), raw(&[1, 0, 0, 0, u32::MAX])] {
        assert!(!feed(&data, LIMIT), "{data:?}");
    }
    // 不存在的站、大到後面相加會溢位的轉乘與步行時間
    for data in [raw(&[1, 1, 0, 1, 0, 1, 0, 0, 0, 0]), raw(&[1, 1, 70_000_000, 0, 0, 0, 0]), raw(&[1, 2, 0, 0, 1, 0, 1, 70_000_000, 0, 0, 0])] {
        assert!(!feed(&data, LIMIT), "{data:?}");
    }
    // 第二個停靠模式的編號差大到 32 位元（WASM）的 usize 會溢位
    assert!(!feed(&raw(&[1, 2, 0, 0, 0, 1, 0, 2, 0, 2, 2, 0, 0, 0, u32::MAX, 0, 0, 0]), LIMIT));
    // 運具編號超出查詢遮罩的 32 位元
    assert!(!feed(&raw(&[1, 2, 0, 0, 0, 1, 32, 2, 0, 2, 1, 0, 0, 0, 1, 0, 0, 0]), LIMIT));
    let bomb = amplified();
    assert!(!feed(&bomb, 64 << 20), "{} 位元組的輸入不該被展開", bomb.len());

    let mut r = Rng(0x5eed_0002);
    for _ in 0..20_000 {
        let mut data = good.clone();
        for _ in 0..1 + r.below(4) {
            let at = r.below(data.len());
            data[at] = r.next() as u8;
        }
        feed(&data, LIMIT);
        let mut junk = raw(&[1]);
        junk.extend((0..r.below(64)).map(|_| if r.below(2) == 0 { r.next() as u8 } else { r.below(6) as u8 }));
        feed(&junk, LIMIT);
    }
}
