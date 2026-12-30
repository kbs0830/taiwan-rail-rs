//! 三種閉塞：前車在哪裡，後車最遠可以開到哪裡。
//!
//! - 固定閉塞：軌道切成一段一段，一段只能有一列車。司機看到號誌機才知道前面空幾段，看不到的時候只能照上一次看到的開。
//! - 準移動閉塞：軌道照樣切段，但車上隨時知道前面空到哪一段的盡頭，自己算煞車。
//! - 移動閉塞：不切段，直接跟著前車的車尾。

use crate::params::Params;

/// 閉塞方式
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// 固定閉塞
    Fixed,
    /// 準移動閉塞
    Quasi,
    /// 移動閉塞
    Moving,
}
/// 三種閉塞方式，照輸出順序
pub const MODES: [Mode; 3] = [Mode::Fixed, Mode::Quasi, Mode::Moving];

/// 分界點 `first + n × len`；每一站的停車點前方剛好有一個分界（出發號誌機），站間平均切
#[derive(Clone, Copy, Debug)]
pub struct Grid {
    /// 第一個分界的位置（m）
    pub first: f64,
    /// 每一段的長度（m）
    pub len: f64,
    /// 每一個站間切成幾段
    pub per_leg: usize,
}

impl Grid {
    fn new(spacing: f64, block: f64, first: f64) -> Self {
        let per_leg = ((spacing / block + 1e-9) as usize).max(1);
        Self { first, len: spacing / per_leg as f64, per_leg }
    }
    /// 第 `i` 個分界的位置（m）
    pub fn at(&self, i: usize) -> f64 {
        self.first + i as f64 * self.len
    }
    /// 車尾已經離開的最後一個分界
    pub fn cleared(&self, tail: f64) -> Option<usize> {
        let k = (tail - self.first) / self.len;
        if k < 0.0 { None } else { Some(k as usize) }
    }
    /// 第一個不在 x 後面的分界
    pub fn ahead(&self, x: f64) -> usize {
        ((x - self.first) / self.len).ceil().max(0.0) as usize
    }
}

/// 照閉塞方式切出的號誌分段
pub fn grid(p: &Params, mode: Mode) -> Grid {
    match mode {
        Mode::Fixed => Grid::new(p.spacing, p.block_fixed, p.gap),
        Mode::Quasi | Mode::Moving => Grid::new(p.spacing, p.block_quasi, p.margin),
    }
}

/// 前車的位置要多久後，後車才會照著做
pub fn info_delay(p: &Params, mode: Mode) -> f64 {
    match mode {
        Mode::Fixed => p.t_update + p.t_driver,
        Mode::Quasi | Mode::Moving => p.t_update,
    }
}

/// 煞車前還要多開幾秒（車上設備的反應時間）；固定閉塞的反應時間已經算在司機確認號誌裡
pub fn reaction(p: &Params, mode: Mode) -> f64 {
    if mode == Mode::Fixed { 0.0 } else { p.t_onboard }
}

/// 後車現在拿到的許可
#[derive(Clone, Copy, Debug)]
pub struct Authority {
    /// 許可開到的位置（m）
    pub end: f64,
    /// 許可的速限（m/s）
    pub cap: f64,
}

/// 看到前方空 `free` 段時的速限；空得夠多（綠燈）就是最高速度
pub fn aspect_cap(p: &Params, free: usize) -> f64 {
    let green = p.aspects - 1;
    if free >= green {
        p.vmax
    } else if free + 1 == green && p.aspects == 4 {
        // 四顯示的第三種燈號：介於注意與平安之間
        (p.vmax + p.caution) * 0.5
    } else {
        p.caution
    }
}

/// `tail` 是前車車尾（已經扣掉傳遞時間），`None` 表示前面沒有車。`next_stop` 是下一個要停的站，沒有就給無限大。
pub fn authority(p: &Params, mode: Mode, g: &Grid, x: f64, tail: Option<f64>, held: Authority, next_stop: f64) -> Authority {
    let free = Authority { end: f64::INFINITY, cap: p.vmax };
    let Some(tail) = tail else { return free };
    match mode {
        Mode::Moving => Authority { end: tail - p.margin, ..free },
        Mode::Quasi => Authority { end: g.cleared(tail).map_or(x, |i| g.at(i) - p.margin), ..free },
        Mode::Fixed => {
            let i = g.ahead(x);
            if g.at(i) - x > p.sight {
                return held;
            }
            let blocks = g.cleared(tail).map_or(0, |c| c.saturating_sub(i)).min(p.aspects - 1);
            let end = g.at(i + blocks);
            // 紅燈在自己要停的那一站之後（或剛好是那一站的出發號誌）：本來就要停，不用先減速
            let cap = if end >= next_stop + p.gap - 1e-6 { p.vmax } else { aspect_cap(p, blocks) };
            Authority { end: end - p.gap, cap: cap.min(p.vmax) }
        }
    }
}
