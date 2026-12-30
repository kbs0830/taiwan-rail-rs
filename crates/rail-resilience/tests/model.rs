//! 小路網，答案可以手算：A(0)—B(1)—C(2)，每段 5 公里、表定跑 600 秒；餘裕 5% → 最快 570 秒。

use rail_resilience::check::violations;
use rail_resilience::net::{Edge, Network, Stop, Train};
use rail_resilience::sim::{Effect, Incident, Model, Params, Strategy, turnarounds};

fn line(single: bool) -> Network {
    let edge = |a, b| Edge {
        a,
        b,
        metres: 5000,
        kind: 0,
        single,
    };
    Network {
        nodes: 3,
        edges: vec![edge(0, 1), edge(1, 2)],
    }
}

fn train(class: u32, express: bool, stops: &[(u32, i32, i32)]) -> Train {
    Train {
        class,
        express,
        line: 0,
        stops: stops.iter().map(|&(node, arr, dep)| Stop { node, arr, dep }).collect(),
    }
}

fn closure(duration: i32) -> Option<Incident> {
    Some(Incident {
        edge: 0,
        effect: Effect::Closure,
        start: 0,
        duration,
    })
}

fn run(net: &Network, trains: &[Train], incident: Option<Incident>, strategy: Strategy) -> Vec<i32> {
    let r = Model::new(net, trains, Params::default()).run(incident, strategy);
    assert_eq!(r.forced, 0);
    r.terminal
}

#[test]
fn closure_delays_the_train_and_its_return_working() {
    let trains = [
        train(1, false, &[(0, 0, 0), (1, 600, 600), (2, 1200, 1200)]),
        train(1, false, &[(2, 1800, 1800), (1, 2400, 2400), (0, 3000, 3000)]),
    ];
    // 去程 900 才進得去：570＋570 → 2040 到（晚 840）。回程接它：2040＋600＝2640 開 → 3780 到（晚 780）
    for strategy in [Strategy::Overtake, Strategy::StrictOrder] {
        assert_eq!(run(&line(false), &trains, closure(900), strategy), [840, 780]);
    }
}

#[test]
fn single_track_meet_waits_for_the_opposing_train() {
    let trains = [train(1, false, &[(0, 0, 0), (1, 600, 600)]), train(2, false, &[(1, 660, 660), (0, 1260, 1260)])];
    // X 900 進、1470 到（晚 870）；Y 等 X 到了再過 60 秒：1530 進、2100 到（晚 840）
    assert_eq!(run(&line(true), &trains, closure(900), Strategy::StrictOrder), [870, 840]);
    // 雙線沒有對向的約束
    assert_eq!(run(&line(false), &trains, closure(900), Strategy::StrictOrder), [870, 210]);
}

#[test]
fn following_train_keeps_the_headway() {
    let trains = [train(1, false, &[(0, 0, 0), (1, 600, 600)]), train(2, false, &[(0, 200, 200), (1, 800, 800)])];
    // Y：900＋180 進；到達也要比 X 晚 180 → 1650（晚 850）
    assert_eq!(run(&line(false), &trains, closure(900), Strategy::StrictOrder), [870, 850]);
}

#[test]
fn express_first_lets_the_express_leave_before_a_late_local() {
    let trains = [train(1, false, &[(0, 0, 0), (1, 600, 600)]), train(2, true, &[(0, 200, 200), (1, 800, 800)])];
    // 解封時快車先走（1470 到，晚 670），區間車晚 180 秒進（1650 到，晚 1050）
    assert_eq!(run(&line(false), &trains, closure(900), Strategy::ExpressFirst), [1050, 670]);
}

#[test]
fn half_speed_only_while_the_incident_lasts() {
    let trains = [train(1, false, &[(0, 0, 0), (1, 600, 600)])];
    let slow = |duration| {
        Some(Incident {
            edge: 0,
            effect: Effect::Slow,
            start: 0,
            duration,
        })
    };
    assert_eq!(run(&line(false), &trains, slow(3600), Strategy::StrictOrder), [540]);
    // 半速走 570 秒走了一半，剩下全速 285 秒 → 855 到
    assert_eq!(run(&line(false), &trains, slow(570), Strategy::StrictOrder), [255]);
}

#[test]
fn turnaround_is_first_in_first_out_within_the_window() {
    let arrive = |class, t| train(class, false, &[(0, t - 600, t - 600), (1, t, t)]);
    let leave = |class, t| train(class, false, &[(1, t, t), (0, t + 600, t + 600)]);
    let trains = [
        arrive(1, 1000),
        arrive(1, 1100),
        leave(1, 1599), // 差 599 秒，折返不及
        leave(1, 1700), // 接第 0 班
        leave(2, 3000), // 車種不同
        leave(1, 1700), // 接第 1 班（剛好 600 秒）
        arrive(3, 1000),
        leave(3, 8201), // 超過 7200 秒不接
    ];
    let legs = line(false).expand(&trains);
    assert_eq!(
        turnarounds(&trains, &legs, Params::default()),
        [None, None, None, Some(0), None, Some(1), None, None]
    );
}

#[test]
fn passing_times_are_interpolated_by_distance() {
    let legs = line(false).expand(&[train(1, false, &[(0, 0, 0), (2, 1200, 1200)])]);
    assert_eq!(
        legs[0].iter().map(|l| (l.dep, l.arr, l.stop)).collect::<Vec<_>>(),
        [(0, 600, false), (600, 1200, true)]
    );
}

/// 兩個方向各 12 班、快慢交錯的單線
fn busy() -> Vec<Train> {
    (0..24)
        .map(|i| {
            let t = 900 * (i / 2) + 450 * (i % 2);
            let (from, to) = if i % 2 == 0 { (0, 2) } else { (2, 0) };
            train((i % 3) as u32, i % 4 == 0, &[(from, t, t), (1, t + 600, t + 660), (to, t + 1260, t + 1260)])
        })
        .collect()
}

#[test]
fn no_incident_means_no_delay_by_construction() {
    // 間隔取 min(標準, 表定)，所以一定是 0；不是在驗證班表本身排得開
    for strategy in ALL {
        assert!(run(&line(true), &busy(), None, strategy).iter().all(|&d| d == 0));
    }
}

#[test]
fn longer_closure_never_reduces_delay_in_timetable_order() {
    let trains = busy();
    let model = Model::new(&line(true), &trains, Params::default());
    let totals: Vec<i64> = (0..60).map(|i| model.run(closure(i * 120), Strategy::StrictOrder).total).collect();
    assert!(totals.windows(2).all(|w| w[1] >= w[0]), "{totals:?}");
}

#[test]
fn same_input_same_output() {
    let trains = busy();
    let again = || Model::new(&line(true), &trains, Params::default()).run(closure(3600), Strategy::ExpressFirst);
    assert_eq!(again(), again());
}

const ALL: [Strategy; 3] = [Strategy::Overtake, Strategy::StrictOrder, Strategy::ExpressFirst];

#[test]
fn a_late_train_that_is_not_in_the_way_can_be_passed() {
    // X 被封閉擋在起點；Y 從中間站出發、表定排在 X 後面
    let trains = [
        train(1, false, &[(0, 0, 0), (2, 1200, 1200)]),
        train(2, false, &[(1, 800, 800), (2, 1400, 1400)]),
    ];
    assert_eq!(run(&line(false), &trains, closure(900), Strategy::StrictOrder), [840, 820]);
    assert_eq!(run(&line(false), &trains, closure(900), Strategy::Overtake), [840, 0]);
}

#[test]
fn a_train_less_than_a_minute_late_keeps_its_place() {
    let trains = [
        train(1, false, &[(0, 0, 0), (2, 1200, 1200)]),
        train(2, false, &[(1, 605, 605), (2, 1205, 1205)]),
    ];
    // X 在第二段表定 600 開、實際 620；Y 表定 605，X 只晚 20 秒所以要等它
    let at = Model::new(&line(false), &trains, Params::default()).times(closure(50), Strategy::Overtake);
    assert_eq!(at[0][1], Some((620, 1200)));
    assert_eq!(at[1][0].map(|t| t.0), Some(625));
}

#[test]
fn single_track_meet_only_moves_to_a_node_with_a_second_track() {
    // 中間節點只有一股道：兩段單線是同一個區段。X 晚了，Y 先整段走完，X 才能進
    let trains = [
        train(1, false, &[(0, 0, 0), (1, 600, 600), (2, 1200, 1200)]),
        train(2, false, &[(2, 1300, 1300), (0, 2500, 2500)]),
    ];
    let model = Model::new(&line(true), &trains, Params::default());
    assert!(!model.passable()[1]);
    let at = model.times(closure(1800), Strategy::Overtake);
    assert_eq!(at[1][0].map(|t| t.0), Some(1300));
    assert!(at[0][0].is_some_and(|x| at[1][1].is_some_and(|y| x.0 >= y.1 + 60)), "{at:?}");
    assert_eq!(run(&line(true), &trains, closure(1800), Strategy::StrictOrder), [1740, 1640]);
    assert_eq!(run(&line(true), &trains, closure(1800), Strategy::Overtake), [2500, 0]);
}

#[test]
fn a_planned_overtake_marks_the_node_as_passable() {
    let trains = [
        train(1, false, &[(0, 0, 0), (1, 600, 1200), (2, 1800, 1800)]),
        train(2, true, &[(0, 300, 300), (2, 1500, 1500)]),
    ];
    assert!(Model::new(&line(false), &trains, Params::default()).passable()[1]);
}

#[test]
fn physical_constraints_hold_on_a_busy_line() {
    for single in [false, true] {
        let (net, trains, params) = (line(single), busy(), Params::default());
        let model = Model::new(&net, &trains, params);
        for edge in 0..2 {
            for duration in (0..40).map(|i| i * 300) {
                for effect in [Effect::Closure, Effect::Slow] {
                    let incident = Some(Incident {
                        edge,
                        effect,
                        start: 1800,
                        duration,
                    });
                    for strategy in ALL {
                        let bad = violations(&net, &model, params, incident, strategy);
                        assert!(bad.is_empty(), "單線 {single} 邊 {edge} {duration} 秒 {strategy:?}：{bad:?}");
                        assert_eq!(model.run(incident, strategy).forced, 0);
                    }
                }
            }
        }
    }
}

#[test]
fn a_planned_mid_edge_overlap_does_not_grow_under_an_incident() {
    // 同向、同一段：Y 晚 60 秒開、表定早 100 秒到（插值誤差的那種重疊）
    let net = line(false);
    let trains = [
        train(1, false, &[(0, 100, 100), (1, 700, 700)]),
        train(2, false, &[(0, 160, 160), (1, 600, 600)]),
    ];
    let params = Params::default();
    let model = Model::new(&net, &trains, params);
    let slow = Some(Incident {
        edge: 0,
        effect: Effect::Slow,
        start: 0,
        duration: 3600,
    });
    for strategy in ALL {
        // 沒有事故：照表定，不因為重疊而誤點
        assert_eq!(model.times(None, strategy)[1][0], Some((160, 600)));
        // 半速：X 1240 到；Y 最多照表定的重疊提早 100 秒，不能自己全速穿過去
        let at = model.times(slow, strategy);
        assert_eq!((at[0][0], at[1][0]), (Some((100, 1240)), Some((160, 1140))), "{strategy:?}");
        assert!(violations(&net, &model, params, slow, strategy).is_empty());
    }
}
