//! Phase 0 門檻：不追撞、不超速、加減速連續、最小班距跟手算公式一致。

use rail_lab::headway::{at_speed, free_run, required_block, with_stops};
use rail_lab::motion::{Braking, DT};
use rail_lab::params::{INPUTS, PRESETS, Params};
use rail_lab::signal::{MODES, Mode, grid};
use rail_lab::sim::{Train, simulate};

const NAMES: [&str; 3] = ["高捷", "EMU900", "700T"];

fn preset(n: usize) -> Params {
    Params::from_input(&PRESETS[n])
}

/// 固定種子的亂數，失敗時才重現得出來
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next()
    }
}

struct Seen {
    min_gap: f64,
    max_over: f64,
    max_da: f64,
    max_back: f64,
    max_brake: f64,
}

/// 跑一次，順便量：前車車尾到後車車頭最近幾公尺、超速多少、一步之內加速度變多少、有沒有倒退
fn watch(p: &Params, mode: Mode) -> (Vec<Train>, Seen) {
    let brk = Braking::new(p);
    let plan = free_run(p, &brk);
    let mut last: Vec<(f64, f64)> = vec![(0.0, 0.0); p.trains];
    let mut seen = Seen { min_gap: f64::INFINITY, max_over: 0.0, max_da: 0.0, max_back: 0.0, max_brake: 0.0 };
    let trains = simulate(p, &brk, &plan, mode, |_, all| {
        for (k, tr) in all.iter().enumerate() {
            if !tr.present || tr.gone {
                continue;
            }
            let s = tr.state;
            seen.max_over = seen.max_over.max(s.v - p.vmax);
            seen.max_da = seen.max_da.max((s.a - last[k].1).abs());
            seen.max_back = seen.max_back.max(last[k].0 - s.x);
            seen.max_brake = seen.max_brake.max(-s.a / p.brake(s.v));
            last[k] = (s.x, s.a);
            if k > 0 && all[k - 1].present && !all[k - 1].gone {
                seen.min_gap = seen.min_gap.min(all[k - 1].state.x - p.length - s.x);
            }
        }
    });
    (trains, seen)
}

fn check(p: &Params, mode: Mode, what: &str) -> Vec<Train> {
    let (trains, s) = watch(p, mode);
    // 停站時前車在前方一個月台以外：車距最少也有安全餘裕（固定閉塞是停在號誌前的距離）
    let floor = if mode == Mode::Fixed { p.gap } else { p.margin };
    assert!(s.min_gap >= floor - 0.5, "{what} {mode:?}：車距只剩 {:.2} m（餘裕 {floor}）", s.min_gap);
    assert!(s.max_over <= 1e-6, "{what} {mode:?}：超速 {:.4} m/s", s.max_over);
    assert!(s.max_da <= p.jerk * DT * 1.01, "{what} {mode:?}：一步之內加速度變了 {:.3}（上限 {:.3}）", s.max_da, p.jerk * DT);
    assert!(s.max_back <= 0.0, "{what} {mode:?}：倒退 {:.4} m", s.max_back);
    // 實際煞車最多比規劃的常用煞車大 5%（motion.rs 的 TRIM；速度變了一點，多給 1% 誤差）
    assert!(s.max_brake <= 1.06, "{what} {mode:?}：煞得比常用煞車重 {:.3} 倍", s.max_brake);
    for tr in &trains {
        assert!(tr.gone && tr.arrive.len() == p.stations, "{what} {mode:?}：有車沒跑完");
    }
    trains
}

#[test]
fn never_collides_never_speeds_never_jerks() {
    for (n, name) in NAMES.iter().enumerate() {
        for mode in MODES {
            for delay in [0.0, 60.0, 180.0, 600.0] {
                let p = Params { delay, ..preset(n) };
                check(&p, mode, &format!("{name} 多停 {delay}"));
            }
        }
    }
}

#[test]
fn still_safe_with_random_inputs() {
    let mut r = Rng(0x1234_5678_9abc_def1);
    for round in 0..400 {
        let mut i = PRESETS[round % 3];
        let vmax = r.range(30.0, 320.0);
        i[1] = r.range(20.0, 500.0);
        i[2] = vmax;
        i[3] = r.range(0.2, 1.3);
        i[8] = r.range(0.4, 1.4);
        i[9] = i[8] * r.range(0.4, 1.0);
        i[11] = r.range(0.3, 1.5);
        i[12] = r.range(-20.0, 10.0);
        i[13] = r.range(3.0, 6.0);
        i[14] = r.range(500.0, 9000.0);
        i[15] = r.range(15.0, 120.0);
        i[17] = r.range(30.0, 500.0);
        i[18] = 5.0;
        i[19] = r.range(0.0, 300.0);
        i[20] = r.range(1.0, 5.0);
        i[21] = r.range(20.0, 200.0);
        i[22] = r.range(0.0, 5.0);
        i[23] = r.range(0.0, 6.0);
        i[24] = r.range(0.0, 3.0);
        i[28] = 3.0 + (round % 2) as f64;
        i[29] = r.range(20.0, 100.0);
        i[30] = r.range(50.0, 2000.0);
        let mut p = Params::from_input(&i);
        p.block_fixed = required_block(&p, &Braking::new(&p)) * r.range(1.0, 2.0);
        for mode in MODES {
            check(&p, mode, &format!("第 {round} 組 {i:?}"));
        }
    }
}

#[test]
fn garbage_input_does_not_panic() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.0, 1e308] {
        let out = rail_lab::scenario(&[bad; INPUTS]);
        assert!(out.len() > 8 && out.len() < 100_000, "{bad}：輸出 {} 格", out.len());
    }
}

/// 班距比最小班距短時後車會一路排隊：逐格的軌跡要蓋到最後一班到終點，到站那一刻車也真的在站上
#[test]
fn tracks_cover_the_last_arrival() {
    let with = |n: usize, set: &[(usize, f64)]| {
        let mut i = PRESETS[n];
        for (k, v) in set {
            i[*k] = *v;
        }
        i
    };
    let cases = [
        ("高鐵班距 180", with(2, &[(17, 180.0)])),
        ("高鐵下坡、停 300、多停 600", with(2, &[(12, -20.0), (15, 300.0), (17, 180.0), (19, 600.0)])),
        ("EMU900 班距 120", with(1, &[(17, 120.0)])),
        ("高捷班距 60", with(0, &[(17, 60.0)])),
        ("高捷班距 60、停 90、多停 180", with(0, &[(15, 90.0), (17, 60.0), (19, 180.0)])),
        ("高捷預設", PRESETS[0]),
    ];
    for (name, input) in cases {
        let out = rail_lab::scenario(&input);
        let (trains, stations, every, samples) = (out[1] as usize, out[2] as usize, out[3], out[4] as usize);
        let goal = out[5] * (stations - 1) as f32;
        let times = rail_lab::HEAD + 3 * rail_lab::PER_MODE + stations * 2;
        let tracks = times + 3 * trains * stations * 2;
        assert_eq!(out.len(), tracks + 3 * trains * samples * 3, "{name}");
        assert!(samples <= 602, "{name}：{samples} 格");
        for m in 0..3 {
            for k in 0..trains {
                let arrive = out[times + ((m * trains + k) * stations + stations - 1) * 2];
                assert!((samples - 1) as f32 * every >= arrive, "{name} 第 {m} 種第 {k} 班：{arrive} 秒才到，只記到 {}", (samples - 1) as f32 * every);
                let x = |i: usize| out[tracks + ((m * trains + k) * samples + i) * 3];
                let i = (arrive / every).ceil() as usize;
                assert!(x(i) >= goal - 1.0, "{name} 第 {m} 種第 {k} 班：到站後在 {}，終點是 {goal}", x(i));
                assert!(x(samples - 1).is_nan(), "{name} 第 {m} 種第 {k} 班：最後一格還在線上");
            }
        }
    }
}

/// 煞停距離：等減速時的手算是 v²/2b ＋ 加速度變化率造成的 vb/2j（再扣一個很小的 b³/24j²）
#[test]
fn braking_distance_matches_hand_formula() {
    for (n, name) in NAMES.iter().enumerate().take(2) {
        let p = preset(n);
        let brk = Braking::new(&p);
        let (v, b, j) = (p.vmax, p.brake(0.0), p.jerk);
        let hand = v * v / (2.0 * b) + v * b / (2.0 * j);
        let got = brk.distance(&p, v, 0.0);
        assert!((got - hand).abs() < 0.2, "{name}：{got:.2} vs 手算 {hand:.2}");
    }
}

/// 模型自己煞停的距離，跟公式一樣（用實際跑的軌跡量）
#[test]
fn trains_stop_exactly_at_stations() {
    for (n, name) in NAMES.iter().enumerate() {
        let p = preset(n);
        let brk = Braking::new(&p);
        let run = free_run(&p, &brk);
        assert_eq!(run.arrive.len(), p.stations);
        for k in 1..p.stations {
            let i = (run.arrive[k] / DT) as usize;
            let miss = k as f64 * p.spacing - run.states[i].x;
            assert!(miss.abs() < 0.3, "{name} 第 {k} 站：離停車點 {miss:.3} m");
        }
    }
}

/// 動能的變化＝（牽引力－阻力）做的功：全力加速時逐步檢查
#[test]
fn energy_is_conserved_while_accelerating() {
    for (n, name) in NAMES.iter().enumerate() {
        let p = preset(n);
        let run = free_run(&p, &Braking::new(&p));
        let (mut work, mut peak) = (0.0, 0.0);
        for w in run.states.windows(2) {
            if w[1].v < w[0].v {
                break;
            }
            work += (w[0].a + w[1].a) * 0.5 * p.mass * (w[1].x - w[0].x);
            peak = w[1].v;
        }
        let kinetic = 0.5 * p.mass * peak * peak;
        assert!((work / kinetic - 1.0).abs() < 0.005, "{name}：做功 {work:.0} J、動能 {kinetic:.0} J");
    }
}

/// 不停站的最小班距跟手算公式一致：用等速的軌跡量「後車需要的地方，前車什麼時候清空」
#[test]
fn line_headway_matches_hand_formula() {
    for (n, name) in NAMES.iter().enumerate() {
        let p = preset(n);
        let brk = Braking::new(&p);
        let v = p.vmax;
        let stop = brk.distance(&p, v, 0.0);
        for mode in MODES {
            let g = grid(&p, mode);
            let hand = match mode {
                Mode::Fixed => (p.sight + 2.0 * g.len + p.length) / v + p.t_update + p.t_driver,
                Mode::Quasi => (stop + p.t_onboard * v + p.margin + g.len + p.length) / v + p.t_update,
                Mode::Moving => (stop + p.t_onboard * v + p.margin + p.length) / v + p.t_update,
            };
            // 等速軌跡：車頭在 x 的時刻是 x / v
            let mut measured: f64 = 0.0;
            for k in 0..4000 {
                let x = 20_000.0 + k as f64 * 5.0;
                let (seen_at, clear) = match mode {
                    Mode::Fixed => {
                        let i = g.ahead(x);
                        (g.at(i) - p.sight, g.at(i + 2))
                    }
                    Mode::Quasi => (x, g.at(g.ahead(x + stop + p.t_onboard * v + p.margin))),
                    Mode::Moving => (x, x + stop + p.t_onboard * v + p.margin),
                };
                let delay = if mode == Mode::Fixed { p.t_update + p.t_driver } else { p.t_update };
                measured = measured.max((clear + p.length - seen_at) / v + delay);
            }
            let api = at_speed(&p, &brk, &g, mode, v);
            println!("{name} {mode:?}：手算 {hand:.1} 秒、量到 {measured:.1} 秒");
            assert!((api - hand).abs() < 1e-6, "{name} {mode:?}：{api} vs {hand}");
            assert!((measured - hand).abs() < 0.3, "{name} {mode:?}：{measured} vs {hand}");
        }
    }
}

/// 第 2 班車跟「前面沒有車」的跑法最多差幾公尺（第 2 班之後都一樣，只看一班）
fn disturbed(p: &Params, mode: Mode) -> f64 {
    let brk = Braking::new(p);
    let plan = free_run(p, &brk);
    // 班距取 DT 的整數倍，兩邊的步子才對得齊
    let shift = (p.headway / DT).round() as usize;
    let last = (p.stations - 1) as f64 * p.spacing;
    let (mut step, mut worst) = (0usize, 0.0f64);
    simulate(p, &brk, &plan, mode, |_, all| {
        step += 1;
        let running = step > shift && all[1].present && !all[1].gone && all[1].state.x < last - 1.0;
        if let Some(free) = plan.states.get(step.saturating_sub(shift)).filter(|_| running) {
            worst = worst.max((free.x - all[1].state.x).abs());
        }
    });
    worst
}

/// 有停站的最小班距（閉塞時間算出來的），跟真的放兩班車下去跑一致：
/// 班距剛好這麼長時後車的跑法跟前面沒有車一樣，再短 6 秒就會被影響
#[test]
fn station_headway_matches_simulation() {
    for (n, name) in NAMES.iter().enumerate() {
        for aspects in [3, 4] {
            for mode in MODES {
                let mut p = Params { delay: 0.0, recovery: 0.0, trains: 2, aspects, ..preset(n) };
                let brk = Braking::new(&p);
                if aspects == 4 {
                    p.block_fixed = required_block(&p, &brk);
                }
                let h = with_stops(&p, &brk, &free_run(&p, &brk), mode);
                let at = |headway: f64| disturbed(&Params { headway: (headway / DT).ceil() * DT, ..p }, mode);
                let (ok, bad) = (at(h.seconds + 0.5), at(h.seconds - 6.0));
                println!("{name} {aspects} 顯示 {mode:?}：最小班距 {:.1} 秒（卡在 {:.0} m）；多 0.5 秒差 {ok:.2} m、少 6 秒差 {bad:.2} m", h.seconds, h.at);
                assert!(ok < 0.5, "{name} {mode:?}：班距夠了，後車還是差了 {ok:.2} m");
                assert!(bad > 1.0, "{name} {mode:?}：班距不夠，後車卻沒有被影響（{bad:.2} m）");
            }
        }
    }
}

/// 固定 ≥ 準移動 ≥ 移動
#[test]
fn moving_block_is_never_worse() {
    for n in 0..3 {
        let p = preset(n);
        let brk = Braking::new(&p);
        let run = free_run(&p, &brk);
        let h = MODES.map(|m| with_stops(&p, &brk, &run, m).seconds);
        assert!(h[0] >= h[1] && h[1] >= h[2], "{h:?}");
    }
}

/// 起動加速度與功率算出來的加速過程，跟維基百科列的 EMU900 分段加速度同一個量級
#[test]
fn emu900_acceleration_is_plausible() {
    let p = preset(1);
    let run = free_run(&p, &Braking::new(&p));
    let at = |kmh: f64| run.states.iter().position(|s| s.v >= kmh / 3.6).unwrap_or(0) as f64 * DT;
    let low = 50.0 / at(50.0);
    let high = 60.0 / (at(110.0) - at(50.0));
    println!("EMU900 0–50：{low:.2} km/h/s（公開值 2.52），50–110：{high:.2}（公開值 1.44）");
    assert!((low / 2.52 - 1.0).abs() < 0.15);
    assert!((high / 1.44 - 1.0).abs() < 0.25);
}
