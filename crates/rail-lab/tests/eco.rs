//! 節能駕駛：不比「加速－定速－煞車」耗電、給越多時間越省、時間剛好用完；跟最佳控制的條件式與動態規劃對照。

use rail_lab::eco::*;
use rail_lab::params::{INPUTS, PRESETS, Params};

const NAMES: [&str; 3] = ["高捷", "EMU900", "700T"];
const LENGTHS: [f64; 3] = [1200.0, 6000.0, 35_000.0];
const HILLS: [&[f64]; 5] = [&[0.0], &[-10.0], &[8.0], &[0.0, 12.0, -12.0, 0.0], &[-20.0, 0.0, 15.0, -25.0, 5.0]];

fn leg(n: usize, regen: f64, grades: &[f64]) -> Leg {
    Leg::new(Params::from_input(&PRESETS[n]), LENGTHS[n], regen, grades)
}

#[test]
fn never_worse_than_baseline_and_monotone_in_time() {
    for (n, name) in NAMES.iter().enumerate() {
        for hills in HILLS {
            for regen in [0.0, 0.3, 0.6, 0.9, 1.0] {
                let l = leg(n, regen, hills);
                let quickest = l.fastest().expect("爬得上去").trip.time;
                let (mut last, mut last_base) = (f64::INFINITY, f64::INFINITY);
                for step in 0..=40 {
                    let time = quickest * (1.0 + step as f64 * 0.005);
                    let what = format!("{name} {hills:?} 回收 {regen} 多給 {:.1}%", step as f64 * 0.5);
                    let (best, base) = (l.solve(time).expect(&what), l.baseline(time).expect(&what));
                    let (e, b) = (l.energy(&best.trip), l.energy(&base.trip));
                    assert!((best.trip.time - time).abs() < 0.01 && (base.trip.time - time).abs() < 0.01, "{what}：{} 秒、要 {time}", best.trip.time);
                    assert!(e <= b, "{what}：{e} > 基準 {b}");
                    assert!(e <= last + 1e-9, "{what}：時間變多反而多用電 {last} → {e}");
                    let top = l.speeds(&best.drive).into_iter().fold(0.0, f64::max);
                    assert!(top <= l.vmax() + 1e-9, "{what}：超速 {top}");
                    (last, last_base) = (e, last_base.min(b));
                }
            }
        }
    }
}

/// 平路上最佳解要滿足的條件（最佳控制的 Hamiltonian 固定不變）：
/// w(V) + V·w′(V) = η·w(U) + V²·w′(V)/U，V 是定速、U 是開始煞車的速度、w 是單位質量的阻力。搜尋的程式沒有用到這個式子
#[test]
fn flat_solution_satisfies_optimality_condition() {
    let mut checked = 0;
    // 站距放長，才會真的定速跑一段（平常的站距多半加速完就該惰行）
    for (n, name, length) in [(0, NAMES[0], 6000.0), (1, NAMES[1], 30_000.0), (2, NAMES[2], 100_000.0)] {
        let p = Params::from_input(&PRESETS[n]);
        let w = |v: f64| p.resistance(v);
        let dw = |v: f64| p.davis[1] + 2.0 * p.davis[2] * v;
        for regen in [0.0, 0.3, 0.6] {
            let l = Leg::new(p, length, regen, &[0.0]);
            let quickest = l.fastest().expect("跑得完").trip.time;
            for more in [0.1, 0.15, 0.2] {
                let d = l.solve(quickest * (1.0 + more)).expect("跑得完").drive;
                let v = d.cruise;
                if v > l.vmax() - 0.1 || !cruises(&l, &d) {
                    continue;
                }
                let u = l.brake_point(&d).1;
                // 由條件式解出 U：左右差對 U 單調
                let side = |u: f64| regen * w(u) + v * v * dw(v) / u - w(v) - v * dw(v);
                let (mut lo, mut hi) = (0.5, v);
                for _ in 0..60 {
                    let mid = (lo + hi) * 0.5;
                    if side(mid) > 0.0 { lo = mid } else { hi = mid }
                }
                println!("{name} 回收 {regen} 多給 {more}：定速 {:.1}、開始煞車 {:.1}、條件式 {:.1} km/h", v * 3.6, u * 3.6, hi * 3.6);
                assert!((u / hi - 1.0).abs() < 0.08, "{name} {regen} {more}：{u} vs {hi}");
                checked += 1;
            }
        }
    }
    assert!(checked >= 6, "只檢查到 {checked} 組");
}

/// 有沒有真的定速跑一段（站太近的話還沒到定速就該惰行了）
fn cruises(l: &Leg, d: &Drive) -> bool {
    l.speeds(d).iter().filter(|v| (**v - d.cruise).abs() < 1e-9).count() > 5
}

/// 回收率 100% 時煞車不浪費，平路上最省的就是不惰行；回收越多，惰行能省的比例越少
#[test]
fn coasting_is_worth_less_with_better_regeneration() {
    for (n, name) in NAMES.iter().enumerate() {
        let saved = [0.0, 0.3, 0.6, 1.0].map(|regen| {
            let l = leg(n, regen, &[0.0]);
            let time = l.fastest().expect("跑得完").trip.time * 1.1;
            1.0 - l.energy(&l.solve(time).expect("跑得完").trip) / l.energy(&l.baseline(time).expect("跑得完").trip)
        });
        println!(
            "{name} 多給 10%，比基準省：回收 0／30／60／100% → {:.1}／{:.1}／{:.1}／{:.1}%",
            saved[0] * 100.0,
            saved[1] * 100.0,
            saved[2] * 100.0,
            saved[3] * 100.0
        );
        assert!(saved[0] > saved[1] && saved[1] > saved[2] && saved[2] > saved[3], "{saved:?}");
        assert!(saved[3] < 0.002, "{saved:?}");
    }
}

/// 另外寫一個逐秒的積分（0.02 秒一步）重開同一種開法，時間與能量要一樣；牽引、煞車都不超過車子做得到的
#[test]
fn matches_time_domain_integration() {
    for (n, name) in NAMES.iter().enumerate() {
        let p = Params::from_input(&PRESETS[n]);
        let l = leg(n, 0.0, &[0.0]);
        let b = l.solve(l.fastest().expect("跑得完").trip.time * 1.08).expect("跑得完");
        let (mut x, mut v, mut t, mut pull, mut brake) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
        let dt = 0.02;
        // 從速度 v 用常用煞車停下來的距離
        let stop = |v: f64| {
            (0..200)
                .map(|i| {
                    let s = v * (i as f64 + 0.5) / 200.0;
                    s / p.brake(s) * v / 200.0
                })
                .sum::<f64>()
        };
        while t < 5000.0 {
            let a = if x + stop(v) >= LENGTHS[n] {
                -p.brake(v)
            } else if x >= b.drive.coast {
                -p.resistance(v) / p.mass
            } else {
                p.accel(v).min((b.drive.cruise - v) / dt)
            };
            let force = a * p.mass + p.resistance(v);
            let next = (v + a * dt).max(0.0);
            let dx = (v + next) * 0.5 * dt;
            if force > 0.0 {
                pull += force * dx
            } else {
                brake -= force * dx
            }
            (x, v, t) = (x + dx, next, t + dt);
            if v == 0.0 {
                break;
            }
        }
        println!(
            "{name}：{:.1}／{t:.1} 秒、牽引 {:.2}／{:.2} kWh、煞車 {:.2}／{:.2} kWh",
            b.trip.time,
            b.trip.traction / 3.6e6,
            pull / 3.6e6,
            b.trip.braking / 3.6e6,
            brake / 3.6e6
        );
        assert!((t / b.trip.time - 1.0).abs() < 0.005 && (pull / b.trip.traction - 1.0).abs() < 0.01 && (brake / b.trip.braking - 1.0).abs() < 0.02);
        assert!((x - LENGTHS[n]).abs() < 5.0, "停在 {x}");
    }
}

/// 對照組：位置 × 動能的動態規劃，目標是能量＋λ×時間。完全不假設要用哪幾種開法。只用在測試，太慢不放進 wasm。
/// 動能用「停得下來的上限」的比例當格子，格子之間內插。回傳照這個策略實際開一趟的（時間、能量 kWh）
fn dynamic(n: usize, regen: f64, grades: &[f64], lambda: f64) -> (f64, f64) {
    const X: usize = 400;
    const K: usize = 500;
    const FORCES: usize = 21;
    let p = Params::from_input(&PRESETS[n]);
    let dx = LENGTHS[n] / X as f64;
    let speed = |k: f64| (2.0 * k.max(0.0)).sqrt();
    let mut cap = vec![0.0; X + 1];
    for i in (0..X).rev() {
        let mid = cap[i + 1] + p.brake(speed(cap[i + 1])) * dx * 0.5;
        cap[i] = f64::min(cap[i + 1] + p.brake(speed(mid)) * dx, p.vmax * p.vmax * 0.5);
    }
    // 從 k 用第 f 種力走一格：0～19 是滑行到全力牽引，20 是維持原速，煞車一律由上限壓下來
    let go = |i: usize, k: f64, f: usize| -> Option<(f64, f64, f64)> {
        let grade = 9.81 * grades[i * grades.len() / X] / 1000.0;
        let net = |k: f64| p.accel(speed(k)) * (f as f64 / 19.0) - (1.0 - f as f64 / 19.0) * p.resistance(speed(k)) / p.mass - grade;
        let full = |k: f64| p.accel(speed(k)) - grade;
        let to = if f == 20 { k.min(k + full(k) * dx) } else { k + net(k + net(k) * dx * 0.5) * dx }.min(cap[i + 1]);
        if to < 0.0 || k + to <= 0.0 {
            return None;
        }
        let work = p.mass * (to - k + (p.resistance(speed((k + to) * 0.5)) / p.mass + grade) * dx);
        Some((to, if work > 0.0 { work } else { regen * work }, 2.0 * dx / (speed(k) + speed(to))))
    };
    let look = |value: &[f64], i: usize, k: f64| {
        let u = if cap[i] > 0.0 { (k / cap[i]).clamp(0.0, 1.0) * K as f64 } else { 0.0 };
        let a = (u as usize).min(K - 1);
        value[a] + (value[a + 1] - value[a]) * (u - a as f64)
    };
    let mut table = vec![vec![0.0; K + 1]; X + 1];
    let pick = |after: &[f64], i: usize, k: f64| {
        (0..FORCES).filter_map(|f| go(i, k, f)).map(|(to, e, t)| (e + lambda * t + look(after, i + 1, to), to, e, t)).min_by(|a, b| a.0.total_cmp(&b.0))
    };
    for i in (0..X).rev() {
        table[i] = (0..=K).map(|u| pick(&table[i + 1], i, cap[i] * u as f64 / K as f64).map_or(1e15, |v| v.0)).collect();
    }
    let (mut k, mut time, mut energy) = (0.0, 0.0, 0.0);
    for i in 0..X {
        let (_, to, e, t) = pick(&table[i + 1], i, k).expect("走得下去");
        (k, time, energy) = (to, time + t, energy + e);
    }
    (time, energy / 3.6e6)
}

/// 平路上差不到 1%；有坡的路切換點法沒有「上坡前先加速、下坡前先收油」，照實印出差多少，最多容許 5%
#[test]
fn close_to_dynamic_programming() {
    let mut checked = 0;
    for (n, hills) in [(1, HILLS[0]), (1, HILLS[3]), (1, HILLS[4]), (0, HILLS[0]), (0, HILLS[3]), (2, HILLS[0]), (2, HILLS[4])] {
        for regen in [0.0, 0.6] {
            let l = leg(n, regen, hills);
            let quickest = l.fastest().expect("跑得完").trip.time;
            for lambda in [1.0e5, 2.0e5, 5.0e5, 1.0e6, 3.0e6, 1.0e7] {
                let (time, dp) = dynamic(n, regen, hills, lambda);
                if time < quickest * 1.01 || time > quickest * 1.4 {
                    continue;
                }
                let mine = l.energy(&l.solve(time).expect("跑得完").trip);
                let base = l.energy(&l.baseline(time).expect("跑得完").trip);
                println!(
                    "對照 {} {hills:?} 回收 {regen} 多給 {:.1}%：動態規劃 {dp:.3}、切換點 {mine:.3}、基準 {base:.3} kWh，差 {:.2}%",
                    NAMES[n],
                    (time / quickest - 1.0) * 100.0,
                    (mine / dp - 1.0) * 100.0
                );
                let limit = if hills.len() == 1 { 0.01 } else { 0.05 };
                // 差額用基準的耗電當分母：下坡回收多的時候淨用電接近 0，用它當分母沒有意義
                assert!((mine - dp) / base < limit, "{} {hills:?} {regen}：{mine} vs {dp}", NAMES[n]);
                checked += 1;
            }
        }
    }
    assert!(checked >= 20, "只比了 {checked} 組");
}

#[test]
fn output_layout_and_garbage() {
    let out = rail_lab::eco_scenario(&DEMO);
    assert_eq!(out.len(), 2 + rail_lab::ECO_CURVE * 3 + 21 + 3 * rail_lab::ECO_SPEEDS);
    assert!(out.iter().all(|v| v.is_finite()));
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.0, 1e308] {
        let out = rail_lab::eco_scenario(&[bad; ECO_INPUTS]);
        assert!(out[0] == rail_lab::ECO_FORMAT, "{bad}");
    }
    let mut steep = DEMO;
    (steep[INPUTS + 4], steep[3], steep[4]) = (35.0, 0.1, 100.0);
    assert_eq!(rail_lab::eco_scenario(&steep).len(), 1, "爬不上去要說爬不上去");
}
