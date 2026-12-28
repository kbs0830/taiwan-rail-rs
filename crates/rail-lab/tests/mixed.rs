//! 快慢車待避：不追撞、不超速（含彎股）、道岔一次一班車、解鎖後才放行；壓縮出來的時刻表真的開得動。

use rail_lab::headway::{free_run, with_stops};
use rail_lab::mixed::*;
use rail_lab::motion::{Braking, DT};
use rail_lab::params::{INPUTS, PRESETS};
use rail_lab::signal::Mode;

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

/// 跑一次，每一步檢查。判斷只用位置與幾何，不用模擬器自己的許可或進路狀態
fn check(l: &Line, kinds: &[usize], plan: &Plan, starts: &[Start], what: &str) -> Vec<Train> {
    let margin = l.kind[SLOW].margin;
    let len = |t: &Train| l.kind[t.kind].length;
    let zones: Vec<(usize, Zone)> = (1..l.stations - 1).flat_map(|k| [(k, l.entry(k)), (k, l.exit(k))]).collect();
    // 每一組道岔上一班是誰、什麼時候離開
    let mut left: Vec<Option<(usize, f64)>> = vec![None; zones.len()];
    let mut now: Vec<Option<usize>> = vec![None; zones.len()];
    let mut last = vec![(0.0, 0.0); kinds.len()];
    let done = simulate(l, kinds, plan, starts, |t, all| {
        let on: Vec<(usize, &Train)> = all.iter().enumerate().filter(|(_, t)| t.present && !t.gone).collect();
        for (i, tr) in &on {
            let (s, p) = (tr.state, &l.kind[tr.kind]);
            assert!(s.v <= p.vmax + 1e-6, "{what}：第 {i} 班超速 {}", s.v);
            assert!(s.x >= last[*i].0, "{what}：第 {i} 班倒退");
            assert!((s.a - last[*i].1).abs() <= p.jerk * DT * 1.01, "{what}：第 {i} 班加速度跳了 {}", s.a - last[*i].1);
            assert!(-s.a <= p.brake(s.v) * 1.06, "{what}：第 {i} 班煞車過重");
            last[*i] = (s.x, s.a);
            if tr.side > 0 && s.x > l.entry(tr.side).from && s.x - len(tr) < l.exit(tr.side).to {
                assert!(s.v <= l.diverge, "{what}：第 {i} 班在彎股開 {:.3}，限速 {:.3}（位置 {:.1}）", s.v, l.diverge, s.x);
            }
        }
        for (n, (i, a)) in on.iter().enumerate() {
            for (j, b) in &on[n + 1..] {
                // 兩班車（含安全餘裕）重疊的那一段，一定整段在兩組道岔之間、而且走不同軌道
                let (from, to) = ((a.state.x - len(a)).max(b.state.x - len(b)), a.state.x.min(b.state.x));
                let parted = |k: usize| k > 0 && a.side != b.side && from >= l.entry(k).to && to <= l.exit(k).from;
                let clear = parted(a.side) || parted(b.side);
                assert!(to < from - margin + 0.5 || clear, "{what}：t={t} 第 {i}、{j} 班太近 {from:.1}～{to:.1}");
                // 閉塞：正線同一段裡只能有一班車（在側線裡的那一截不算正線）
                let main = |tr: &Train| {
                    let (mut lo, mut hi) = (tr.state.x - len(tr), tr.state.x);
                    if tr.side > 0 {
                        let (e, x) = (l.entry(tr.side).to, l.exit(tr.side).from);
                        if lo >= e && lo < x {
                            lo = x
                        }
                        if hi > e && hi <= x {
                            hi = e
                        }
                    }
                    (lo, hi)
                };
                let ((la, ha), (lb, hb)) = (main(a), main(b));
                // 進站道岔把閉塞切開：前車整列過了道岔、後車走另一條軌道而且還沒過道岔，就不在同一段（道岔另外有上鎖檢查）
                let split = |k: usize| {
                    let e = l.entry(k).to;
                    k > 0 && a.side != b.side && ((la >= e && hb <= e) || (lb >= e && ha <= e))
                };
                if la < ha && lb < hb && !split(a.side) && !split(b.side) {
                    let block = |x: f64| ((x - l.grid.first) / l.grid.len).floor();
                    assert!(block(ha) < block(lb) || block(hb) < block(la), "{what}：t={t} 第 {i}、{j} 班在同一個閉塞 {la:.1}～{ha:.1}、{lb:.1}～{hb:.1}");
                }
            }
        }
        for (z, (k, zone)) in zones.iter().enumerate() {
            let inside: Vec<usize> = on.iter().filter(|(_, tr)| tr.state.x > zone.from && tr.state.x - len(tr) < zone.to).map(|(i, _)| *i).collect();
            assert!(inside.len() <= 1, "{what}：t={t} 第 {k} 站的道岔上有 {inside:?}");
            match (now[z], inside.first()) {
                (Some(who), None) => (now[z], left[z]) = (None, Some((who, t))),
                (Some(who), Some(i)) => assert_eq!(who, *i, "{what}：第 {k} 站的道岔中間沒有空過就換車"),
                (None, Some(i)) => {
                    if let Some((who, at)) = left[z] {
                        let turn = (all[who].side == *k) != (all[*i].side == *k);
                        let wait = l.release + if turn { l.throw } else { 0.0 };
                        assert!(t - at >= wait - 1e-9, "{what}：第 {k} 站的道岔空出 {} 秒就放行，要 {wait} 秒", t - at);
                    }
                    now[z] = Some(*i);
                }
                (None, None) => {}
            }
        }
    });
    let done = done.unwrap_or_else(|| panic!("{what}：有車沒跑完"));
    let end = l.stations - 1;
    for (i, side) in plan.iter().enumerate() {
        if i + 1 < plan.len() {
            let passed = done[i + 1].arrive[end] < done[i].arrive[end];
            assert_eq!(passed, *side > 0, "{what}：第 {i} 班跟第 {} 班的先後不對", i + 1);
        }
    }
    done
}

fn random(r: &mut Rng, round: usize) -> Case {
    let mut i = DEMO;
    for (at, train) in [(0, round % 2), (INPUTS, (round / 2) % 2)] {
        i[at..at + INPUTS].copy_from_slice(&PRESETS[train]);
        i[at + 1] = r.range(50.0, 400.0);
        i[at + 2] = r.range(60.0, 200.0);
        i[at + 3] = r.range(0.3, 1.2);
        i[at + 4] = r.range(3000.0, 10_000.0);
        i[at + 8] = r.range(0.4, 1.2);
        i[at + 9] = i[at + 8] * r.range(0.5, 1.0);
        i[at + 11] = r.range(0.3, 1.5);
        i[at + 15] = r.range(15.0, 120.0);
    }
    i[12] = r.range(-15.0, 8.0);
    i[13] = r.range(3.0, 7.99);
    i[14] = r.range(2000.0, 12_000.0);
    i[21] = r.range(20.0, 200.0);
    i[22] = r.range(0.0, 4.0);
    i[24] = r.range(0.0, 3.0);
    i[30] = r.range(50.0, 2000.0);
    let x = &mut i[INPUTS * 2..];
    x[0] = r.range(60.0, 500.0);
    x[1] = r.range(2.0, 8.99);
    x[2] = r.range(0.0, 1023.0);
    x[3] = r.range(0.0, 255.0);
    x[4] = r.range(0.0, 8.0);
    x[5] = r.range(0.0, 400.0);
    x[6] = r.range(25.0, 90.0);
    x[7] = r.range(30.0, 200.0);
    x[8] = r.range(0.0, 20.0);
    x[9] = r.range(0.0, 20.0);
    Case::from_input(&i)
}

#[test]
fn never_collides_and_switches_unlock_first() {
    let mut r = Rng(0x1234_5678_9abc_def1);
    let mut passes = 0;
    for round in 0..400 {
        let c = random(&mut r, round);
        let pairs = c.pairs();
        let mut plan = uniform(&c, 0);
        for i in pairs {
            plan[i] = r.range(0.0, (c.line.stations - 1) as f64) as usize;
            passes += usize::from(plan[i] > 0);
        }
        check(&c.line, &c.kinds, &plan, &starts(&c), &format!("第 {round} 組 {plan:?}"));
    }
    println!("400 組亂數、{passes} 次待避");
    assert!(passes > 200);
}

#[test]
fn demo_is_safe_for_every_station() {
    let c = Case::from_input(&DEMO);
    for late_by in [0.0, 60.0, 300.0, 900.0] {
        for late in 0..c.kinds.len() {
            let c = Case { late, late_by, ..Case::from_input(&DEMO) };
            for k in 0..c.line.stations - 1 {
                check(&c.line, &c.kinds, &uniform(&c, k), &starts(&c), &format!("示範 第 {late} 班晚 {late_by}、第 {k} 站"));
            }
        }
    }
}

/// 沒有道理的待避（後面不是快車、不是中間站）直接拒絕，不會有假的超車
#[test]
fn impossible_overtaking_is_refused() {
    let c = Case::from_input(&DEMO);
    let at = |i: usize, k: usize| {
        let mut p = uniform(&c, 0);
        p[i] = k;
        simulate(&c.line, &c.kinds, &p, &starts(&c), |_, _| ()).is_none()
    };
    assert!(at(1, 2) && at(0, c.line.stations - 1) && at(0, 99));
    assert!(!at(0, 2));
}

/// 壓縮出來的開車時刻：照著開，每一班都跟前面沒有車時一樣；再早 12 秒，就有車晚到（短個幾秒只會在進站前稍微慢一點，到站時刻看不出來）
#[test]
fn compressed_timetable_really_runs() {
    let mut r = Rng(0x0dd0_1234_5678_9abc);
    let mut slack = 0;
    let mut tried = 0;
    for round in 0..120 {
        let c = if round == 0 { Case::from_input(&DEMO) } else { random(&mut r, round) };
        let l = &c.line;
        for k in [0, 1, l.stations - 2] {
            let plan = uniform(&c, k);
            let at = compress(l, &mut Paths::default(), &c.kinds, &plan).expect("壓縮得出來");
            let delay = |at: &[Start]| {
                let done = simulate(l, &c.kinds, &plan, at, |_, _| ()).expect("跑得完");
                let mut worst = 0.0f64;
                for (i, tr) in done.iter().enumerate() {
                    let free = solo(l, tr.kind, tr.side).expect("跑得完");
                    for s in (1..l.stations).filter(|s| free.arrive[*s].is_finite()) {
                        // 待避站之後從壓縮排的那個開車時刻算起
                        let planned = if tr.side > 0 && s > tr.side { at[i].1 + free.arrive[s] - free.depart[tr.side] } else { at[i].0 + free.arrive[s] };
                        worst = worst.max(tr.arrive[s] - planned);
                    }
                }
                worst
            };
            let ok = delay(&at);
            assert!(ok <= 1.0, "第 {round} 組第 {k} 站：照壓縮的時刻開還是晚了 {ok:.2} 秒");
            for i in 1..at.len() {
                let mut early = at.clone();
                early[i..].iter_mut().for_each(|t| *t = (t.0 - 12.0, t.1 - 12.0));
                if early[i].0 < early[i - 1].0 {
                    continue;
                }
                tried += 1;
                slack += usize::from(delay(&early) <= 0.25);
            }
        }
    }
    println!("提早 12 秒還不受影響的：{slack}／{tried}");
    assert!(slack * 20 <= tried, "壓得不夠緊：{slack}／{tried}");
}

/// 只有慢車、道岔不花時間時，跟單一車種那一套（閉塞時間法）算的最小班距一樣
#[test]
fn slow_only_matches_single_type_headway() {
    let mut i = DEMO;
    (i[INPUTS * 2 + 8], i[INPUTS * 2 + 9]) = (0.0, 0.0);
    let c = Case::from_input(&i);
    let p = &c.line.kind[SLOW];
    let brk = Braking::new(p);
    let old = with_stops(p, &brk, &free_run(p, &brk), Mode::Quasi).seconds;
    let new = compress(&c.line, &mut Paths::default(), &[SLOW, SLOW], &vec![0, 0]).expect("壓縮得出來")[1].0;
    println!("慢車最小間隔：混跑 {new:.1} 秒、單一車種 {old:.1} 秒");
    assert!((new - old).abs() < 2.0, "{new} vs {old}");
}

fn free(c: &Case) -> [Solo; 2] {
    [SLOW, FAST].map(|k| solo(&c.line, k, 0).expect("跑得完"))
}

/// 三對快慢車，逐對換站的結果跟窮舉（全部組合）比；延誤不會是負的
#[test]
fn search_matches_brute_force() {
    let mut r = Rng(0x7777_1234_5678_9abc);
    let (mut same, mut total, mut worst) = (0, 0, 0.0f64);
    for round in 0..16 {
        let mut c = if round == 0 { Case::from_input(&DEMO) } else { random(&mut r, round) };
        c.kinds = vec![SLOW, FAST, SLOW, FAST, SLOW, FAST];
        let n = c.line.stations - 1;
        let free = free(&c);
        let found = search(&c, &free);
        let cost = found.cost.expect("跑得完");
        let none = found.uniform[0].expect("跑得完");
        assert!(cost.riders <= none.riders && cost.riders >= -1.0 && cost.trains >= -1.0, "{cost:?} {none:?}");
        let mut best = f64::INFINITY;
        for x in 0..n * n * n {
            let plan = vec![x % n, 0, x / n % n, 0, x / n / n, 0];
            let done = simulate(&c.line, &c.kinds, &plan, &starts(&c), |_, _| ()).expect("跑得完");
            best = best.min(rail_lab::mixed::cost(&c, &free, &done).riders);
        }
        total += 1;
        same += usize::from(cost.riders <= best + 1e-6);
        let more = cost.riders / best.max(1.0) - 1.0;
        if more > 1e-6 {
            println!("第 {round} 組：逐對換站 {:.0}、窮舉 {best:.0}（多 {:.1}%）", cost.riders, more * 100.0);
        }
        worst = worst.max(more);
    }
    println!("逐對換站跟窮舉一樣好：{same}／{total}，最差多 {:.1}%", worst * 100.0);
    assert!(same * 10 >= total * 8 && worst < 0.1);
}

#[test]
fn output_layout_and_garbage() {
    let out = rail_lab::mixed_scenario(&DEMO);
    let (n, stations, samples, plans) = (out[1] as usize, out[2] as usize, out[5] as usize, out[6] as usize);
    assert_eq!((n, stations, plans), (6, 6, 6));
    assert_eq!(out.len(), rail_lab::MIXED_HEAD + plans * rail_lab::PER_PLAN + n + 2 * n * (stations * 2 + samples * 2));
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.0, 1e308] {
        let out = rail_lab::mixed_scenario(&[bad; MIXED_INPUTS]);
        assert!(out[0] == rail_lab::MIXED_FORMAT && out.len() < 100_000, "{bad}：{} 格", out.len());
    }
}

#[test]
fn every_station_output_matches_full_output() {
    let full = rail_lab::mixed_scenario(&DEMO);
    let mut input = DEMO;
    input[rail_lab::mixed::EVERY] = 1.0;
    let every = rail_lab::mixed_scenario(&input);
    let (n, stations, samples, plans) = (every[1] as usize, every[2] as usize, every[5] as usize, every[6] as usize);
    assert_eq!((every[0], plans), (rail_lab::EVERY_FORMAT, stations - 1));
    let (head, block) = (rail_lab::MIXED_HEAD, n * (stations * 2 + samples * 2));
    assert_eq!(every.len(), head + plans * (rail_lab::PER_PLAN + block));
    // 不待避與每一站的五個數字，兩種輸出要一模一樣
    let numbers = head..head + plans * rail_lab::PER_PLAN;
    assert_eq!(every[numbers.clone()], full[numbers]);
    // 不待避的到離站時刻也一樣
    let (a, b) = (head + plans * rail_lab::PER_PLAN, head + full[6] as usize * rail_lab::PER_PLAN + n);
    let same = |x: &f32, y: &f32| x == y || (x.is_nan() && y.is_nan());
    assert!(every[a..a + n * stations * 2].iter().zip(&full[b..]).all(|(x, y)| same(x, y)));
}
