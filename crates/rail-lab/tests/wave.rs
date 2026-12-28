//! 綠波：不追撞、不超速、不冒進；提早放慢不比照常開晚到、不比它耗能、不多停；前車沒誤點時兩者相同。

use rail_lab::motion::DT;
use rail_lab::params::INPUTS;
use rail_lab::wave::*;

const SPACINGS: [f64; 5] = [2000.0, 4000.0, 6000.0, 9000.0, 15_000.0];
const BLOCKS: [f64; 4] = [1200.0, 2000.0, 2500.0, 3000.0];

fn case(spacing: f64, block: f64, late: f64, riders: f64) -> Case {
    let mut i = DEMO;
    i[0] += riders * 0.065;
    (i[14], i[27], i[INPUTS + 1]) = (spacing, block, late);
    Case::from_input(&i).expect("開得到")
}

/// 逐步檢查：號誌開之前車頭不過停車號誌機前的停車點（更不會到前車車尾）、不超速、只往前、停在站上
fn check(c: &Case, r: &Run, what: &str) {
    let p = &c.p;
    for (i, pair) in r.trace.windows(2).enumerate() {
        let (was, s) = (pair[0], pair[1]);
        let t = i as f64 * DT;
        assert!(s.v <= p.vmax + 1e-6 && s.v >= 0.0 && s.x >= was.x - 1e-9, "{what}：{t} 秒 {s:?}");
        if t < c.clear {
            let signal = c.home();
            assert!(s.x <= (signal - p.gap).max(0.0) + 0.5, "{what}：{t} 秒冒進，{} 公尺、號誌在 {signal}", s.x);
            assert!(s.x < p.spacing - p.length, "{what}：追撞");
        }
    }
    let end = r.trace.last().expect("有開");
    assert!(end.v == 0.0 && (p.spacing - end.x).abs() < 1.0, "{what}：停在 {}", end.x);
}

#[test]
fn invariants() {
    for spacing in SPACINGS {
        for block in BLOCKS {
            for riders in [0.0, 1000.0] {
                for step in 0..=12 {
                    let late = f64::from(step) * 30.0;
                    let c = case(spacing, block, late, riders);
                    let what = format!("站距 {spacing}、閉塞 {block}、晚 {late}、{riders} 人");
                    let (a, b) = c.compare().expect(&what);
                    check(&c, &a, &what);
                    check(&c, &b, &what);
                    assert!(b.time <= a.time, "{what}：晚到 {} > {}", b.time, a.time);
                    assert!(b.net <= a.net, "{what}：耗能 {} > {}", b.net, a.net);
                    assert!(b.stops <= a.stops, "{what}：多停 {} > {}", b.stops, a.stops);
                    if step == 0 {
                        assert!(a.stops == 0 && a.trace == b.trace, "{what}：準點時兩種要一樣");
                    }
                }
            }
        }
    }
}

/// 示範情境：晚 3 分鐘，照常開停一次，提早放慢不用停
#[test]
fn demo_avoids_the_stop() {
    let (a, b) = Case::from_input(&DEMO).expect("開得到").compare().expect("開得到");
    println!(
        "照常 {:.1} 秒 {:.2} kWh 停 {} 次 {:.0} 秒；放慢到 {:.0} km/h {:.1} 秒 {:.2} kWh 停 {} 次",
        a.time,
        a.net,
        a.stops,
        a.waited,
        b.cap * 3.6,
        b.time,
        b.net,
        b.stops
    );
    assert_eq!((a.stops, b.stops), (1, 0));
    assert!(b.net < a.net * 0.7, "{} vs {}", b.net, a.net);
}

/// 二分搜尋只試一小部分速度：跟每 1 km/h 全部試一遍比，不能差太多
#[test]
fn search_is_close_to_trying_every_speed() {
    for late in [60.0, 90.0, 120.0, 150.0, 180.0, 210.0, 240.0, 270.0, 300.0] {
        let c = case(6000.0, 2000.0, late, 0.0);
        let (a, b) = c.compare().expect("開得到");
        let every = (SLOWEST..=130)
            .filter_map(|kmh| c.drive(f64::from(kmh) / 3.6))
            .filter(|r| r.time <= a.time && (r.stops < a.stops || (r.stops == a.stops && r.net < a.net * 0.99)))
            .map(|r| (r.stops, r.net))
            .chain([(a.stops, a.net)])
            .min_by(|x, y| x.partial_cmp(y).expect("不是 NaN"))
            .expect("至少有照常開");
        println!("晚 {late}：二分 {:.2} kWh 停 {}，全部試 {:.2} kWh 停 {}（照常 {:.2}）", b.net, b.stops, every.1, every.0, a.net);
        assert!(b.stops == every.0 && b.net <= every.1 * 1.02, "晚 {late}：{} vs {}", b.net, every.1);
    }
}

#[test]
fn output_layout_and_garbage() {
    let out = rail_lab::wave_scenario(&DEMO);
    assert_eq!(out.len(), rail_lab::WAVE_HEAD + 2 * rail_lab::WAVE_PER_RUN + 2 * rail_lab::WAVE_SPEEDS);
    assert!(out.iter().all(|v| v.is_finite()));
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.0, 1e308] {
        assert!(rail_lab::wave_scenario(&[bad; WAVE_INPUTS])[0] == rail_lab::WAVE_FORMAT, "{bad}");
    }
}
