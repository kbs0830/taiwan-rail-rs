//! 一串列車照班表開，第 1 班在某一站多停幾秒，看後面怎麼被影響。

use crate::headway::{MAX_STEPS, Run, SLACK, end_of_line};
use crate::motion::{Braking, DT, Limits, State, step};
use crate::params::Params;
use crate::signal::{Authority, Mode, authority, grid, info_delay, reaction};

/// 模擬中的一班車
pub struct Train {
    /// 目前的運動狀態
    pub state: State,
    /// 有沒有在線上：前一班離開起點之前，後車還不能進來
    pub present: bool,
    /// 是否已經開出模型
    pub gone: bool,
    next: usize,
    leave: f64,
    held: Authority,
    /// 每一站的到站時刻（秒）
    pub arrive: Vec<f64>,
    /// 每一站的離站時刻（秒）
    pub depart: Vec<f64>,
}

impl Train {
    /// 號誌允許這班車開到哪裡
    pub fn authority_end(&self) -> f64 {
        self.held.end
    }
}

/// 每一步之後呼叫一次 `watch(時刻, 全部的車)`；回傳每班車的到離站時刻
pub fn simulate(p: &Params, brk: &Braking, plan: &Run, mode: Mode, mut watch: impl FnMut(f64, &[Train])) -> Vec<Train> {
    let g = grid(p, mode);
    let lag = (info_delay(p, mode) / DT).ceil() as usize;
    let react = reaction(p, mode);
    let end = end_of_line(p);
    let mut trains: Vec<Train> = (0..p.trains)
        .map(|_| Train {
            state: State::default(),
            present: false,
            gone: false,
            next: 1,
            leave: 0.0,
            held: Authority { end: 0.0, cap: p.vmax },
            arrive: vec![],
            depart: vec![],
        })
        .collect();
    // 每班車最近幾步的車尾位置，後車看到的是 lag 步以前的
    let mut tails = vec![vec![f64::NEG_INFINITY; lag + 1]; p.trains];
    for i in 0..MAX_STEPS {
        let t = i as f64 * DT;
        let slot = i % (lag + 1);
        // 全部的車都看同一個時刻的前車：先記位置，再一起動
        for (k, tr) in trains.iter().enumerate() {
            tails[k][slot] = if tr.gone {
                f64::INFINITY
            } else if tr.present {
                tr.state.x - p.length
            } else {
                f64::NEG_INFINITY
            };
        }
        for k in 0..p.trains {
            let ahead = if k == 0 { None } else { Some(tails[k - 1][(slot + 1) % (lag + 1)]) };
            let tr = &mut trains[k];
            if tr.gone {
                continue;
            }
            let planned = k as f64 * p.headway;
            if !tr.present {
                if t < planned || ahead.is_some_and(|tail| tail < p.margin.max(p.gap)) {
                    continue;
                }
                tr.present = true;
                tr.arrive.push(planned);
            }
            let stop = if tr.next < p.stations { tr.next as f64 * p.spacing } else { f64::INFINITY };
            // 開過最後一站就離開模型，不再受前車影響（前車比它早走至少一個停站時間）
            let ahead = if tr.next < p.stations { ahead.filter(|x| x.is_finite()) } else { None };
            tr.held = authority(p, mode, &g, tr.state.x, ahead, tr.held, stop);
            if t < tr.leave {
                tr.state.a = 0.0;
            } else {
                let was = tr.state;
                // 許可開到的地方已經包含下一站：反正會在站上停下來，照進站的煞車就好
                let limit = if tr.held.end >= stop - SLACK { f64::INFINITY } else { tr.held.end };
                tr.state = step(p, brk, was, &Limits { cap: tr.held.cap, stop, authority: limit, reaction: react });
                if was.v == 0.0 && tr.state.v > 0.0 && tr.depart.len() < tr.arrive.len() {
                    tr.depart.push(t);
                }
                if tr.state.v == 0.0 && stop - tr.state.x < 20.0 && tr.next < p.stations {
                    let now = t + DT;
                    let extra = if k == 0 && tr.next == p.delay_at { p.delay } else { 0.0 };
                    tr.leave = (now + p.dwell - p.recovery).max(planned + plan.depart[tr.next]) + extra;
                    tr.arrive.push(now);
                    tr.next += 1;
                }
            }
            if tr.state.x >= end {
                tr.gone = true;
            }
        }
        watch(t, &trains);
        if trains.iter().all(|tr| tr.gone) {
            break;
        }
    }
    trains
}
