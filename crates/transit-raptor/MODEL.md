# transit-raptor: model and rules

RAPTOR over a timetable graph: earliest arrival from one station to every other, by number of rides. No timetable data is included.

## 規則
- 時間是服務日 0 點起算的秒數，跨午夜續算（25:10 ＝ 90600）。
- 標籤是「人在這一站」的時刻。下車或走到之後，過了這一站的最少轉乘時間才能上車；起點不用。
- 走路可以接走路：建表時把步行邊補成任兩站最短（傳遞閉包）。
- 一輪多搭一班。只有「抵達時間、搭幾次」兩個準則時，每輪留一個最早抵達就是完整的 Pareto 集合，不需要 McRAPTOR 的標籤袋；
  要再加票價或步行距離才需要。
- 停靠站一樣但會超車的班次拆成不同組，每組內後車不超過前車。
- 輕軌是環狀：每個發車時刻收兩圈，坐滿一圈不必換車。
