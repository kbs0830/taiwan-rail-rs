# 參與開發 · Contributing

## 中文

- 這個倉庫是從作者網站的原始碼**單向匯出**的。歡迎開 issue 與 PR；PR 不會直接合併，而是搬回上游後在下一次匯出出現，作者欄會保留你的署名。
- 送出前請跑：

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace --all-features
cargo build --workspace --lib --release --target wasm32-unknown-unknown
```

- 不要提交任何真實時刻表或其他第三方資料；測試用自己編的小路網。
- 不要加第三方套件，除非先在 issue 討論過。
- 送出的內容以 `MIT OR Apache-2.0` 雙授權釋出。

## English

- This repository is a **one-way export** from the author's website source. Issues and pull requests are welcome; pull requests are ported upstream (keeping your authorship) and appear in the next export rather than being merged here.
- Run the four commands above before submitting.
- Do not commit real timetables or other third-party data; tests use small made-up networks.
- Discuss any new dependency in an issue first.
- Unless you state otherwise, any contribution you submit is dual licensed as `MIT OR Apache-2.0`, without additional terms.
