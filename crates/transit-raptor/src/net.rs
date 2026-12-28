//! 統一時刻表圖：車站、班次、步行邊。時間一律是「服務日 00:00 起算的秒數」，跨午夜續算（25:10 ＝ 90600）。

pub const DAY: i32 = 86_400;

/// 運具。順序就是 `Station::system`、`Trip::system` 的編號，也是查詢遮罩的位元
pub const SYSTEMS: [&str; 4] = ["tra", "thsr", "krtc", "klrt"];
pub const TRA: u8 = 0;
pub const THSR: u8 = 1;
pub const KRTC: u8 = 2;
pub const KLRT: u8 = 3;

/// 座標怎麼來的
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    /// 來源直接給車站座標
    Exact,
    /// 跟另一個系統同一棟，用對方的座標
    Shared,
    /// 站名對得上的 YouBike 站（多半在出口旁）的平均
    Exits,
    /// 前後兩個已知站之間等分（只能畫圖，不能拿來判斷 500 公尺）
    Between,
    /// 只知道在哪個鄉鎮，用鄉鎮的中心（只能畫圖）
    Town,
}

impl Place {
    /// 準到可以拿來找 500 公尺內的站
    #[must_use]
    pub fn walkable(self) -> bool {
        matches!(self, Self::Exact | Self::Shared | Self::Exits)
    }
}

#[derive(Clone, Debug)]
pub struct Station {
    pub system: u8,
    pub code: String,
    pub zh: String,
    pub lon: f64,
    pub lat: f64,
    pub place: Place,
    /// 到了這一站（下車或走到）之後，最少要多久才能搭上車
    pub change: i32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stop {
    pub station: u32,
    pub arr: i32,
    pub dep: i32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Trip {
    pub system: u8,
    pub no: String,
    pub stops: Vec<Stop>,
}

/// 步行邊：`seconds` 只算走路，不含對方車站的 `change`
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Walk {
    pub from: u32,
    pub to: u32,
    pub seconds: i32,
}

#[derive(Clone, Debug, Default)]
pub struct Graph {
    pub stations: Vec<Station>,
    pub trips: Vec<Trip>,
    pub walks: Vec<Walk>,
}
