//! 輸入參數。順序跟 `src/features/rail-lab/lib/presets.ts` 的 `toInput` 一樣，`scripts/lib/rail-lab-wasm.test.ts` 會比對。

/// 輸入陣列的長度
pub const INPUTS: usize = 32;
/// 一次模擬最多幾班車
pub const MAX_TRAINS: usize = 10;
/// 一次模擬最多幾站
pub const MAX_STATIONS: usize = 8;
const G: f64 = 9.81;

/// 一組列車、線路與號誌參數
#[derive(Clone, Copy, Debug)]
pub struct Params {
    /// 列車：質量 kg、長度 m、最高速度 m/s
    pub mass: f64,
    /// 車長（m）
    pub length: f64,
    /// 最高速度（m/s）
    pub vmax: f64,
    /// 平直軌道的起動加速度 m/s²、牽引功率 W
    pub a_start: f64,
    /// 牽引功率（W）
    pub power: f64,
    /// Davis 行車阻力 R = A + Bv + Cv²（N，v 用 m/s）
    pub davis: [f64; 3],
    /// 常用煞車：`v_low` 以下是 `b_low`，到 `v_high` 線性變成 `b_high`
    pub b_low: f64,
    /// 高速段的常用煞車減速度（m/s²）
    pub b_high: f64,
    /// 煞車減速度開始遞減的速度（m/s）
    pub v_low: f64,
    /// 煞車減速度降到高速值的速度（m/s）
    pub v_high: f64,
    /// 加速度變化率上限 m/s³
    pub jerk: f64,
    /// 坡度（上坡是正的，0.01 = 10‰）
    pub grade: f64,
    /// 路線：站數、站距 m、表定停站秒數、其中可以縮短的秒數
    pub stations: usize,
    /// 站距（m）
    pub spacing: f64,
    /// 停站時間（秒）
    pub dwell: f64,
    /// 誤點時停站最多能省幾秒
    pub recovery: f64,
    /// 班表：班距 s、幾班、第 1 班多停幾秒、停在哪一站（0 是起點）
    pub headway: f64,
    /// 列車班數
    pub trains: usize,
    /// 延誤幾秒
    pub delay: f64,
    /// 在第幾站延誤
    pub delay_at: usize,
    /// 號誌：安全餘裕 m、前車位置多久後傳到後車 s、司機確認號誌 s、車上設備反應 s
    pub margin: f64,
    /// 資訊更新週期（秒）
    pub t_update: f64,
    /// 司機反應時間（秒）
    pub t_driver: f64,
    /// 車載設備反應時間（秒）
    pub t_onboard: f64,
    /// 固定閉塞：看得到號誌的距離 m、停在號誌前幾公尺、閉塞長度 m、幾顯示、注意號誌的限速 m/s
    pub sight: f64,
    /// 號誌與設備的作用時間間隔（秒）
    pub gap: f64,
    /// 固定閉塞的區間長度（m）
    pub block_fixed: f64,
    /// 號誌顯示幾位式
    pub aspects: usize,
    /// 注意號誌的限速（m/s）
    pub caution: f64,
    /// 準移動閉塞的區間長度 m
    pub block_quasi: f64,
}

/// 不是數字的值當成下限，其他夾進範圍：輸入來自網址，什麼都可能出現
fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v.is_nan() { lo } else { v.clamp(lo, hi) }
}

impl Params {
    /// 把輸入陣列收進合理範圍後建立參數
    pub fn from_input(i: &[f64; INPUTS]) -> Self {
        let kmh = |v: f64, lo: f64, hi: f64| clamp(v, lo, hi) / 3.6;
        let stations = clamp(i[13], 3.0, MAX_STATIONS as f64) as usize;
        let dwell = clamp(i[15], 10.0, 600.0);
        let b_low = clamp(i[8], 0.2, 2.0);
        let v_low = kmh(i[10], 1.0, 400.0);
        Self {
            mass: clamp(i[0], 10.0, 5000.0) * 1000.0,
            length: clamp(i[1], 10.0, 1000.0),
            vmax: kmh(i[2], 20.0, 350.0),
            a_start: clamp(i[3], 0.1, 2.0),
            power: clamp(i[4], 100.0, 50_000.0) * 1000.0,
            davis: [clamp(i[5], 0.0, 100.0) * 1000.0, clamp(i[6], 0.0, 5.0) * 1000.0, clamp(i[7], 0.0, 0.5) * 1000.0],
            b_low,
            b_high: clamp(i[9], 0.2, b_low),
            v_low,
            v_high: kmh(i[31], 1.0, 400.0).max(v_low + 0.1),
            jerk: clamp(i[11], 0.2, 2.0),
            grade: clamp(i[12], -35.0, 35.0) / 1000.0,
            stations,
            spacing: clamp(i[14], 400.0, 100_000.0),
            dwell,
            recovery: clamp(i[16], 0.0, dwell - 5.0),
            headway: clamp(i[17], 30.0, 3600.0),
            trains: clamp(i[18], 1.0, MAX_TRAINS as f64) as usize,
            delay: clamp(i[19], 0.0, 1800.0),
            delay_at: (clamp(i[20], 0.0, MAX_STATIONS as f64) as usize).clamp(1, stations - 1),
            margin: clamp(i[21], 5.0, 500.0),
            t_update: clamp(i[22], 0.0, 30.0),
            t_driver: clamp(i[23], 0.0, 30.0),
            t_onboard: clamp(i[24], 0.0, 30.0),
            sight: clamp(i[25], 100.0, 2000.0),
            gap: clamp(i[26], 1.0, 90.0),
            block_fixed: clamp(i[27], 100.0, 50_000.0),
            aspects: clamp(i[28], 3.0, 4.0) as usize,
            caution: kmh(i[29], 10.0, 350.0),
            block_quasi: clamp(i[30], 50.0, 50_000.0),
        }
    }

    /// 行車阻力（N）
    pub fn resistance(&self, v: f64) -> f64 {
        self.davis[0] + self.davis[1] * v + self.davis[2] * v * v
    }

    /// 全力加速時的加速度：起動受黏著（起動加速度）限制，之後受功率限制，再扣掉阻力與坡度
    pub fn accel(&self, v: f64) -> f64 {
        let start = self.mass * self.a_start + self.davis[0];
        let force = if v > 0.1 { start.min(self.power / v) } else { start };
        (force - self.resistance(v)) / self.mass - G * self.grade
    }

    /// 常用煞車的減速度（正值）。下坡會變小；阻力當成額外的餘裕，不算進來
    pub fn brake(&self, v: f64) -> f64 {
        let k = ((v - self.v_low) / (self.v_high - self.v_low)).clamp(0.0, 1.0);
        (self.b_low + (self.b_high - self.b_low) * k + G * self.grade).max(0.05)
    }
}

/// 三組參考列車。每個數字的出處寫在 MODEL.md；頁面用的那份在 `presets.ts`，測試會比對兩邊一樣。
pub const PRESETS: [[f64; INPUTS]; 3] = [
    // 高雄捷運紅橘線
    [
        177.6, 65.45, 80.0, 1.0, 1520.0, 1.279, 0.0411, 0.0070, 1.0, 1.0, 80.0, 0.8, 0.0, 6.0, 1200.0, 30.0, 5.0, 130.0, 7.0, 120.0, 2.0, 50.0, 1.0, 4.0, 1.0,
        200.0, 50.0, 500.0, 3.0, 60.0, 200.0, 90.0,
    ],
    // 台鐵 EMU900
    [
        378.6, 205.56, 130.0, 0.7, 4000.0, 2.726, 0.0931, 0.0131, 0.67, 0.67, 130.0, 0.8, 0.0, 5.0, 6000.0, 60.0, 10.0, 300.0, 7.0, 180.0, 1.0, 100.0, 1.0,
        4.0, 1.0, 200.0, 50.0, 2000.0, 3.0, 60.0, 500.0, 140.0,
    ],
    // 高鐵 700T
    [
        503.0, 304.0, 300.0, 0.556, 10_260.0, 8.202, 0.10656, 0.01193, 0.75, 0.34, 70.0, 0.8, 0.0, 4.0, 35_000.0, 60.0, 10.0, 480.0, 7.0, 300.0, 1.0, 100.0,
        1.0, 4.0, 1.0, 200.0, 50.0, 10_000.0, 3.0, 150.0, 1000.0, 300.0,
    ],
];
