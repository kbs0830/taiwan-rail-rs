//! 二進位解碼的強韌性：截斷、長度欄位過大、亂碼都只能回 `None`（或一份有界的資料），不 panic、不配置超大記憶體。
//! 固定種子，每次跑的輸入都一樣；覆蓋引導的版本在倉庫根目錄的 `fuzz/`。整個檔只有一個測試，配置量才量得準。
#![allow(unsafe_code)]

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::SeqCst};

use rail_resilience::net::{Edge, Network, Stop, Train};
use rail_resilience::sim::{Effect, Incident, Model, Params, Strategy};
use rail_resilience::wire::{self, VERSION};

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

fn sample() -> Vec<i32> {
    let edges = (0..4)
        .map(|i| Edge {
            a: i,
            b: i + 1,
            metres: 3000,
            kind: 0,
            single: i == 2,
        })
        .collect();
    let trains: Vec<Train> = (0..3)
        .map(|n| Train {
            class: n,
            express: n == 0,
            line: 0,
            stops: [(0, 0), (2, 600), (4, 1200)]
                .map(|(node, t)| Stop {
                    node,
                    arr: t + n as i32 * 300,
                    dep: t + n as i32 * 300,
                })
                .to_vec(),
        })
        .collect();
    wire::encode(&Network { nodes: 5, edges }, &trains)
}

/// 解得出來的就真的拿去建模型、跑一次：接受的資料不能讓後面爆掉
fn feed(data: &[i32]) -> bool {
    let (ok, peak) = peak_of(|| {
        let Some((net, trains)) = wire::decode(data) else { return false };
        let model = Model::new(&net, &trains, Params::default());
        if !net.edges.is_empty() {
            let incident = Some(Incident {
                edge: 0,
                effect: Effect::Closure,
                start: 0,
                duration: 600,
            });
            model.run(incident, Strategy::Overtake);
        }
        true
    });
    assert!(peak < LIMIT, "配置了 {peak} 位元組：{data:?}");
    ok
}

#[test]
fn hostile_buffers_are_rejected() {
    let good = sample();
    assert!(feed(&good));
    // 每一個長度的截斷
    for len in 0..good.len() {
        assert!(!feed(&good[..len]), "截到 {len}");
    }
    // 多出來的尾巴
    assert!(!feed(&[good.as_slice(), &[0]].concat()));
    // 長度欄位過大或是負的：節點數、邊數、車數、停靠數
    for huge in [-1, i32::MIN, i32::MAX, 1 << 30] {
        for data in [
            vec![VERSION, huge, 0, 0],
            vec![VERSION, 2, huge],
            vec![VERSION, 2, 0, huge],
            vec![VERSION, 2, 0, 1, 0, 0, 0, huge],
        ] {
            assert!(!feed(&data), "{data:?}");
        }
    }
    // 不存在的節點、大到後面相加會溢位的里程與時間
    for data in [
        vec![VERSION, 2, 1, 0, 2, 100, 0, 0, 0],
        vec![VERSION, 2, 1, 0, 1, i32::MAX, 0, 0, 0],
        vec![VERSION, 2, 1, 0, 1, 100, 0, 0, 1, 0, 0, 0, 2, 0, i32::MAX, i32::MAX, 1, i32::MAX, i32::MAX],
        vec![VERSION, 2, 1, 0, 1, 100, 0, 0, 1, 0, 0, 0, 2, 0, i32::MIN, i32::MIN, 1, 0, 0],
    ] {
        assert!(!feed(&data), "{data:?}");
    }
    // 隨機改掉幾格、亂長度的亂碼
    let mut r = Rng(0x5eed_0001);
    let edge_values = [i32::MIN, -1, 0, 1, 2, 5, 100, 1 << 16, 1 << 24, i32::MAX];
    for _ in 0..20_000 {
        let mut data = good.clone();
        for _ in 0..1 + r.below(4) {
            let at = r.below(data.len());
            data[at] = if r.below(2) == 0 {
                edge_values[r.below(edge_values.len())]
            } else {
                r.next() as i32
            };
        }
        feed(&data);
        let mut junk: Vec<i32> = (0..r.below(64))
            .map(|_| if r.below(2) == 0 { r.next() as i32 } else { r.below(8) as i32 })
            .collect();
        if let Some(first) = junk.first_mut() {
            *first = VERSION;
        }
        feed(&junk);
    }
}
