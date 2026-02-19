# pico-agent-os

Rust で書いた Raspberry Pi Pico (RP2040) 向けの最小限 OS。
**AIエージェントのランタイム**として設計され、同一カーネルコードが Pico 本体と Mac のどちらでもそのまま動作する。

```
{"temp":22.352,"led":true}
{"temp":22.933,"led":false}
{"temp":22.933,"led":true}
> {"cmd":"obs"}
{"ok":true,"data":{"Observations":[{"source":0,"ts":12345,"val":{"Int":22933}}...]}}
```

---

## 目次

1. [設計思想 — なぜこのOSを作ったか](#1-設計思想)
2. [OSとは何か — 基礎概念](#2-osとは何か)
3. [アーキテクチャ全体図](#3-アーキテクチャ全体図)
4. [OS基礎概念と実装の対応](#4-os基礎概念と実装の対応)
   - [4.1 ハードウェア抽象化層 (HAL)](#41-ハードウェア抽象化層-hal)
   - [4.2 スケジューラ / プロセスモデル](#42-スケジューラ--プロセスモデル)
   - [4.3 メモリ管理](#43-メモリ管理)
   - [4.4 I/Oサブシステム / デバイスドライバ](#44-ioサブシステム--デバイスドライバ)
   - [4.5 ファイルシステム / 永続ストレージ](#45-ファイルシステム--永続ストレージ)
   - [4.6 IPC / プロセス間通信](#46-ipc--プロセス間通信)
5. [AIエージェント拡張](#5-aiエージェント拡張)
   - [5.1 Observe → Reason → Act ループ](#51-observe--reason--act-ループ)
   - [5.2 Tool Registry — AIのデバイスドライバ](#52-tool-registry--aiのデバイスドライバ)
   - [5.3 Rule Engine — オンデバイス推論](#53-rule-engine--オンデバイス推論)
6. [プロジェクト構成](#6-プロジェクト構成)
7. [ビルド & デプロイ](#7-ビルド--デプロイ)
8. [JSONプロトコルリファレンス](#8-jsonプロトコルリファレンス)
9. [制約・限界・拡張ポイント](#9-制約限界拡張ポイント)

---

## 1. 設計思想

### AIエージェントとマイコンの接点

AI エージェントは「知覚 → 推論 → 行動」を繰り返すプログラムだ。
LLM の推論能力は強力だが、**物理世界との接続**が弱い。

```
[LLM / 推論エンジン]
        ↕ ← ここの接続が貧弱
[センサ・アクチュエータ・物理世界]
```

マイコン（Pico）はリアルタイムで物理世界を読み書きできる。
この OS は「**物理世界に接続するためのエージェントランタイム**」として設計した。

### 3つの設計制約

| 制約 | 意図 |
|------|------|
| **ヒープなし** | 264KB RAM のマイコンでも確実に動作する |
| **ゼロコスト抽象化** | Mac でも Pico でもコンパイル時に同じコードが最適化される |
| **最小限のコード** | カーネル全体で ~870 行。読んで理解できる規模を保つ |

---

## 2. OSとは何か

OS（オペレーティングシステム）の本質は **ハードウェアの複雑さを隠蔽し、アプリケーションに一貫したインターフェイスを提供すること**だ。

### OSの主要な責務

```
┌─────────────────────────────────────────────────────┐
│                  アプリケーション                    │
├─────────────────────────────────────────────────────┤
│  ① ハードウェア抽象化    ─── デバイスの違いを吸収   │
│  ② スケジューリング      ─── 何をいつ実行するか     │
│  ③ メモリ管理            ─── 誰がどのメモリを使うか │
│  ④ I/O管理               ─── 入出力の統一的な扱い   │
│  ⑤ 永続化                ─── 電源を切っても残るデータ│
│  ⑥ プロセス間通信(IPC)   ─── コンポーネント間のやり取り│
├─────────────────────────────────────────────────────┤
│                    ハードウェア                      │
└─────────────────────────────────────────────────────┘
```

通常の OS（Linux など）はこれらすべてをフルスペックで実装する。
pico-agent-os は**組み込みエージェント用途に絞り込み**、各責務を最小限の実装で実現する。

| OS の責務 | Linux | pico-agent-os |
|-----------|-------|---------------|
| ハードウェア抽象化 | デバイスドライバ + VFS | `Hal` ジェネリックトレイト |
| スケジューリング | プリエンプティブ + CFS | 協調的 10ms ティック + ルールエンジン |
| メモリ管理 | 仮想メモリ + malloc/free | ヒープなし、静的確保のみ |
| I/O 管理 | ファイルディスクリプタ + ioctl | Tool Registry (fn ポインタ) |
| 永続化 | ext4 / VFS + syscall | ログ構造化 Flash KV ストア |
| IPC | パイプ / ソケット / シグナル | JSON-over-UART プロトコル |

---

## 3. アーキテクチャ全体図

```
╔══════════════════════════════════════════════════════════════════╗
║                     pico-agent-os 全体像                         ║
╠══════════════════════════════════════════════════════════════════╣
║                                                                   ║
║  ┌─────────────────────────────────────────────────────────┐    ║
║  │            scheduler::run_with_kv()  ← カーネルのコア    │    ║
║  │                                                          │    ║
║  │   ① OBSERVE   ② REASON     ③ ACT      ④ PROTOCOL      │    ║
║  │  sense_all() → evaluate() → dispatch() → handle_request()│    ║
║  │                                                          │    ║
║  │   10ms ごとに1周                                         │    ║
║  └──────┬──────────────┬──────────────┬──────────┬─────────┘    ║
║         │              │              │          │               ║
║  ┌──────▼──┐  ┌────────▼──┐  ┌───────▼───┐  ┌───▼──────────┐  ║
║  │ Tool    │  │  Rule     │  │  Flash    │  │  Protocol    │  ║
║  │Registry │  │  Engine   │  │  KV Store │  │  (JSON/UART) │  ║
║  │(fn ptr) │  │(32 rules) │  │ (64KB)    │  │  LineReader  │  ║
║  └─────────┘  └───────────┘  └───────────┘  └──────────────┘  ║
║                                                                   ║
║  ══════════════ HAL trait 境界 (コンパイル時モノモーフィズム) ═══ ║
║                                                                   ║
║  ┌────────────────────────┐   ┌──────────────────────────────┐  ║
║  │  pico/  (RP2040)       │   │  mac/  (macOS 開発環境)      │  ║
║  │  PicoPin  PicoUsbUart  │   │  MacPin  MacUart(stdin/out)  │  ║
║  │  PicoTimer  PicoFlash  │   │  MacTimer  MacFlash(Vec<u8>) │  ║
║  └────────────────────────┘   └──────────────────────────────┘  ║
╚══════════════════════════════════════════════════════════════════╝
```

### クレート依存関係

```
pico ──┐
mac  ──┼──▶ kernel ──▶ hal
       │      │
       │      └── heapless, serde, serde-json-core
       └── rp2040-hal / std (それぞれのプラットフォームライブラリ)
```

`kernel` クレートは `hal` トレイトのみに依存し、プラットフォーム固有コードを一切含まない。
これが「**同じカーネルが Mac でも Pico でも動く**」仕組みの核心だ。

---

## 4. OS基礎概念と実装の対応

### 4.1 ハードウェア抽象化層 (HAL)

#### OS における HAL の役割

Linux におけるデバイスドライバは「GPIO とは何か」「UART とは何か」を定義し、上位層がハードウェアの違いを意識せずに扱えるようにする。

pico-agent-os では **Rust のトレイト**がその役割を担う。

```
Linux:        syscall(write, fd, ...) ─▶ VFS ─▶ driver ─▶ hardware
pico-agent:   hal.uart().write_byte(b) ─▶ HAL trait ─▶ platform impl
```

#### HAL トレイト定義 (`hal/src/lib.rs`)

```rust
pub trait Hal {
    type Pin:   OutputPin + InputPin;   // GPIO ドライバ
    type Uart:  UartWrite + UartRead;   // シリアル I/O ドライバ
    type Timer: Delay + Instant;        // タイマードライバ
    type Flash: FlashOps;               // フラッシュドライバ

    fn pin(&mut self, id: u8) -> &mut Self::Pin;
    fn uart(&mut self) -> &mut Self::Uart;
    fn timer(&mut self) -> &mut Self::Timer;
    fn flash(&mut self) -> &mut Self::Flash;
}
```

**associated types** (`type Pin`) を使うことで、カーネルは `H: Hal` という型パラメータだけを知れば、コンパイル時にすべての呼び出しが具体的なハードウェア実装へと解決される。実行時のポインタ解決（vtable）は一切ない。

#### ゼロコスト抽象化の仕組み

```rust
// カーネル側のコード
pub fn run_with_kv<H: Hal>(mut hal: H, ...) -> ! {
    hal.uart().write_byte(b'A');  // ← どの実装かは型パラメータで決まる
}

// RP2040 用に特殊化されたコード (コンパイル後)
//   → rp2040_hal::uart::UartPeripheral::write_raw() への直接呼び出し
//   → 仮想関数テーブルなし、インライン化可能

// Mac 用に特殊化されたコード (コンパイル後)
//   → std::io::stdout().write_all() への直接呼び出し
```

このパターンを **モノモーフィゼーション** と呼ぶ。C++ のテンプレート展開に相当する。

#### プラットフォーム別実装

| トレイト | RP2040 (`pico/`) | macOS (`mac/`) |
|----------|------------------|----------------|
| `OutputPin::set_high()` | `EhOutput::set_high(&mut gpio_pin)` | `SIM_LED.store(true, ...)` |
| `UartWrite::write_byte()` | USB CDC serial ループ書き込み | `stdout().write_all(&[b])` |
| `UartRead::read_byte()` | USB poll → serial.read() | Arc<Mutex<VecDeque>> からポップ |
| `Delay::delay_ms()` | タイマーカウンタでビジーウェイト | `thread::sleep()` |
| `Instant::now_us()` | `rp_hal::Timer::get_counter()` | `Instant::elapsed().as_micros()` |
| `FlashOps::erase_sector()` | ROM 関数 + XIP 無効化 | `Vec<u8>` を 0xFF で埋める |

---

### 4.2 スケジューラ / プロセスモデル

#### OS におけるスケジューラの役割

スケジューラは「**誰がいつ CPU を使うか**」を決定する。
Linux の CFS（Completely Fair Scheduler）はプロセスに対して公平な CPU 時間を割り当て、プリエンプション（強制的な切り替え）によって応答性を保証する。

pico-agent-os は**協調的スケジューリング**を採用する。プリエンプションはなく、ループが1周するたびにすべての仕事を処理する。

#### メインループ (`kernel/src/scheduler.rs`)

```
╔═══════════════════════════════════════════════════╗
║  run_with_kv()  ── 10ms ティック協調スケジューラ   ║
╠═══════════════════════════════════════════════════╣
║                                                   ║
║  ① OBSERVE                                       ║
║     tools.sense_all(now_ms)                       ║
║     ─ 全ツールのセンサ関数を順番に呼ぶ            ║
║     ─ 返り値: Vec<Observation, 16>                ║
║                                                   ║
║  ② REASON                                        ║
║     engine.evaluate(&observations, now_ms)        ║
║     ─ 優先度順にルールを評価                      ║
║     ─ 条件一致 & クールダウン経過 → アクション収集 ║
║     ─ 返り値: Vec<Action, 16>                     ║
║                                                   ║
║  ③ ACT                                           ║
║     for action in &actions { dispatch(action) }   ║
║     ─ Flash KV への書き込みはここで実行            ║
║     ─ その他はツールの act 関数にディスパッチ      ║
║                                                   ║
║  ④ PROTOCOL                                      ║
║     UART 受信バイトをドレイン → JSON パース        ║
║     ─ 1ティックに1コマンドまで処理                ║
║                                                   ║
║  ⑤ YIELD                                         ║
║     hal.timer().delay_ms(10)                      ║
║     ─ RP2040: ビジーウェイト（USB ポーリング込み） ║
║     ─ macOS: thread::sleep(10ms)                  ║
║                                                   ║
╚═══════════════════════════════════════════════════╝
```

#### プロセスモデルとの対応

Linux では「プロセス」が独立した実行単位だ。pico-agent-os では**ツール**がそれに相当する。

| Linux プロセス概念 | pico-agent-os での対応 |
|--------------------|------------------------|
| プロセス | `Tool`（センサ/アクチュエータの関数ペア） |
| プロセス ID (PID) | `Tool::id: u8` |
| スケジュール優先度 | `Rule::priority: u8` |
| タイマーシグナル | `Rule::cooldown_ms` による定期発火 |
| システムコール | `tools.dispatch(action)` |
| コンテキストスイッチ | なし（協調的、スタック1本） |

#### プリエンプションを捨てた理由

RP2040 は Cortex-M0+ でありメモリは 264KB。RTOS のコンテキストスイッチには各タスクのスタック（通常 512B〜2KB）が必要で、タスクが増えるほどメモリを食う。

エージェントの観測→推論→行動サイクルは本質的に逐次的なので、協調スケジューリングで十分。全処理が 10ms 以内に終われば問題ない。

---

### 4.3 メモリ管理

#### OS におけるメモリ管理の役割

Linux は **仮想メモリ**でプロセス間のメモリ空間を隔離し、`malloc/free` がヒープを動的に割り当てる。これには MMU（メモリ管理ユニット）が必要だ。

RP2040 には MMU がない。pico-agent-os は**ヒープアロケータを一切使わない**。

#### 静的確保の原則

すべてのデータ構造は**コンパイル時に確定した最大サイズ**を持つ。
[`heapless`](https://docs.rs/heapless) クレートがその基盤を提供する。

```rust
// heapless::Vec — スタックまたはスタティック領域に確保される固定長ベクタ
use heapless::Vec;

let mut observations: Vec<Observation, 16> = Vec::new();  // 最大 16 個
let mut rules: Vec<Rule, 32> = Vec::new();                 // 最大 32 個
let mut line_buf: Vec<u8, 256> = Vec::new();              // 最大 256 バイト
```

`Vec<T, N>` の N はコンパイル時定数。ヒープ確保は発生しない。

#### メモリマップ (RP2040)

```
Flash (2MB):
┌──────────────────────────────────────────────────┐
│ 0x1000_0000  boot2 (256 B)                       │ ← 第2ステージブートローダ
│ 0x1000_0100  Firmware (~109 KB)                  │ ← pico-agent-os 本体
│              ...空き...                           │
│ 0x101F_0000  KV ストア (64 KB = 16 セクタ)       │ ← 永続データ
└──────────────────────────────────────────────────┘

RAM (264KB):
┌──────────────────────────────────────────────────┐
│ 0x2000_0000  スタック & .bss & .data              │
│              ← ヒープ領域なし                    │
└──────────────────────────────────────────────────┘
```

#### メモリ使用量の見積もり

| 構造体 | サイズ (RP2040) |
|--------|----------------|
| `Observation` | ~48 B |
| `Vec<Observation, 16>` | ~768 B |
| `Rule` | ~80 B |
| `Vec<Rule, 32>` | ~2560 B |
| `FlashKv` インデックス | ~512 B (LinearMap<u8, usize, 64>) |
| `LineReader` バッファ | 256 B |
| JSON レスポンスバッファ | 512 B |
| **合計 (概算)** | **< 8 KB** |

RP2040 の 264KB RAM に対して余裕たっぷりだ。

---

### 4.4 I/Oサブシステム / デバイスドライバ

#### OS における I/O の役割

Linux では `/dev/gpio0` や `/dev/ttyUSB0` のような**ファイルとして**デバイスを扱う。`open()` / `read()` / `write()` という統一インターフェイスでどのデバイスも操作できる。

pico-agent-os では **Tool Registry** がデバイスレジストリだ。

#### Tool の構造 (`kernel/src/tool.rs`)

```rust
pub struct Tool {
    pub id: u8,                                          // デバイス番号（PID に相当）
    pub name: &'static str,                              // デバイス名
    pub sense: fn(id: u8, now_ms: u64) -> Observation,  // read() に相当
    pub act:   fn(action: &Action) -> bool,              // write()/ioctl() に相当
}
```

`fn` ポインタを使う理由は「クロージャは状態を持つためヒープが必要になるが、関数ポインタはアドレスのみで 4〜8 バイト」という組み込みの制約による。

#### デバイスの登録（Linux との比較）

```
Linux:                        pico-agent-os:

/dev/temp_sensor              Tool { id: 0, name: "temp", ... }
  ↑ デバイスファイル            ↑ Tool レジストリのエントリ

open("/dev/temp_sensor")      tools.register(Tool { id: 0, ... })
  ↑ ファイルディスクリプタ取得   ↑ ベクタに関数ポインタを追加

read(fd, buf, len)            tools.sense_all(now_ms)
  ↑ データ読み取り               ↑ 全センサを一括ポーリング

write(fd, cmd, len)           tools.dispatch(&action)
  ↑ コマンド書き込み             ↑ ID でルックアップして act() 呼び出し
```

#### sense / act の役割分担

```
OBSERVE フェーズ:
  tools.sense_all(now_ms)
  ─ Tool 0 (temp): ADC4 から生値を読み取り → millidegrees に変換
  ─ Tool 1 (led):  LED_STATE 変数から現在の状態を返す
  ─ Tool 2 (hb):   Value::None を返す（センサなし）

ACT フェーズ:
  tools.dispatch(&Action { target: 1, command: Command::SetHigh })
  ─ id==1 の Tool を線形探索
  ─ (act_led)(&action) を呼ぶ → GPIO25 に SetHigh を書く
```

---

### 4.5 ファイルシステム / 永続ストレージ

#### OS における永続化の役割

Linux の ext4 ファイルシステムはジャーナリングで**電源断耐性**を持ち、B-tree でファイルを管理する。Flash の特性（ページ単位書き込み、セクタ単位消去）のために組み込み向けには JFFS2 や SPIFFS などの専用 FS がある。

pico-agent-os は**ログ構造化 KV ストア**を自前実装する。

#### Flash の物理制約

Flash メモリには通常のRAMにはない制約がある:

```
書き込み: ページ単位 (256 B) でしか書けない
消去:     セクタ単位 (4 KB) でしか消せない
消去後:   全ビットが 1 になる (0xFF)
プログラム: ビットを 0 にする方向のみ (1→0 は可、0→1 は消去が必要)
```

この制約から「**追記型ログ**」が最も自然な設計になる。

#### レコードフォーマット (`kernel/src/flash_kv.rs`)

```
KV 領域 (64KB = 16 × 4KB セクタ):
┌─────────┬─────────┬─────────┬── ... ──┬──────── 0xFF ────────┐
│ record0 │ record1 │ record2 │         │ (未使用, 消去済み)   │
└─────────┴─────────┴─────────┴── ... ──┴──────────────────────┘
                                          ↑
                                        write_head

1レコードのフォーマット:
┌────────┬─────┬──────┬─────────┬──────┬──────────────┐
│ MAGIC  │ key │ type │ val_len │ crc8 │ value bytes  │
│ 0xA5   │ u8  │ u8   │ u8      │ u8   │ 0〜128 bytes │
└────────┴─────┴──────┴─────────┴──────┴──────────────┘
   1B      1B    1B      1B       1B     val_len bytes
```

| type 値 | Value の種類 | バイト数 |
|---------|------------|---------|
| `0x00` | `Bool` | 1 |
| `0x01` | `Int` (i32 LE) | 4 |
| `0x02` | `Float` (固定小数 ×1000) | 4 |
| `0x03` | `Str` (UTF-8) | 0〜32 |
| `0xFF` | Tombstone（削除マーカ） | 0 |

#### 書き込みアルゴリズム

```
put(key=5, value=Int(42)):

1. レコード組み立て:
   [0xA5][0x05][0x01][0x04][CRC8][42, 0, 0, 0]  ← 9 バイト

2. セクタ境界チェック:
   write_head=4090, record_len=9 → 次のセクタ(1)に跨る
   → flash.erase_sector(4096)  ← 新セクタを消去

3. ページ書き込み (256B アライン):
   page_offset = (write_head / 256) * 256 = 3840
   既存ページを読み込み → 新レコードを合成 → program_page(3840, ...)

4. インデックス更新:
   index[5] = 4090  ← key=5 の最新レコード位置

5. write_head += 9
```

#### スキャン（ファイルシステムの `fsck` に相当）

起動時に `FlashKv::init()` が全レコードをスキャンしてインメモリインデックスを再構築する:

```rust
fn scan(&mut self) {
    let mut offset = 0usize;
    loop {
        let mut hdr = [0u8; 5];
        self.flash.read(offset, &mut hdr);
        if hdr[0] != 0xA5 { break; }  // MAGIC なし = 未書き込み領域の終端
        let key = hdr[1];
        let vtype = hdr[2];
        let vlen = hdr[3] as usize;
        if vtype == TYPE_TOMBSTONE {
            self.index.remove(&key);  // 削除マーカ
        } else {
            self.index.insert(key, offset);  // 最新レコードで上書き
        }
        offset += 5 + vlen;
    }
    self.write_head = offset;
}
```

「同じキーに複数のレコード」があれば最後のものが有効。Tombstone はそのキーの削除を意味する。これは **MVCC（Multi-Version Concurrency Control）の最も単純な形**だ。

#### RP2040 の XIP（Execute In Place）

RP2040 は Flash を QSPI 経由で `0x1000_0000` 番地にメモリマップし、そこから直接コードを実行する（XIP）。Flash への書き込み中は XIP を一時停止しなければならない:

```rust
unsafe fn erase_sector(&mut self, sector_offset: usize) {
    let addr = KV_BASE + sector_offset as u32;
    cortex_m::interrupt::free(|_| {         // ① 割り込み禁止
        rom_data::connect_internal_flash();  // ② Flash SSI を直接制御モードに
        rom_data::flash_exit_xip();          // ③ XIP 無効化 ← ここで実行中コードが Flash から実行されなくなる
        rom_data::flash_range_erase(addr, 4096, 1 << 16, 0xD8);  // ④ 消去
        rom_data::flash_flush_cache();       // ⑤ キャッシュフラッシュ
        rom_data::flash_enter_cmd_xip();     // ⑥ XIP 再有効化
    });                                      // ⑦ 割り込み許可
}
```

この操作中は **コードも割り込みも止まる**。数十ミリ秒の停止が生じる。このため Flash KV への書き込みは ACT フェーズ内で行い、UART 受信などへの影響を最小化している。

---

### 4.6 IPC / プロセス間通信

#### OS における IPC の役割

Linux では `pipe()` / `socket()` / `signal()` / `shared memory` など多様な IPC 機構がある。pico-agent-os では外部（PC や別のマイコン）との通信に **JSON-over-UART** を採用した。

#### プロトコル設計 (`kernel/src/protocol.rs`)

```
外部ホスト ──(JSON\n)──▶ Pico ──(JSON\n)──▶ 外部ホスト
           ◀──(JSON\n)──             ◀──(JSON\n)──
```

**選定理由:**
- UART は最もシンプルなシリアル通信（プロトコルスタック不要）
- JSON は人間が読み書きできる（デバッグが容易）
- 改行区切りにより `cat /dev/ttyACM0` だけで受信できる

#### ラインリーダー（UART の行規律に相当）

Linux の `tty` レイヤーは「**行規律（line discipline）**」によって、文字を蓄積して `\n` が来たらアプリに渡す。`LineReader` が同じ役割を担う:

```rust
pub struct LineReader {
    buf: Vec<u8, 256>,  // 最大 256 バイト蓄積
    ready: bool,
}

impl LineReader {
    pub fn feed(&mut self, b: u8) -> Option<&[u8]> {
        if b == b'\n' || b == b'\r' {
            if !self.buf.is_empty() {
                return Some(self.buf.as_slice());  // 1行完成
            }
            return None;
        }
        let _ = self.buf.push(b);  // バッファに追加
        None
    }
}
```

#### リクエスト/レスポンス処理

```rust
// リクエスト deserialize
match from_slice::<Request>(line) {
    Ok((req, _)) => match req.cmd.as_str() {
        "ping" => Response::ok(ResponseData::Pong),
        "obs"  => Response::ok(ResponseData::Observations(dtos)),
        "get"  => kv.get(key).map(ResponseData::Value).into(),
        "put"  => kv.put(key, &val).into(),
        "rules"=> Response::ok(ResponseData::Rules(engine.rule_count())),
        _      => Response::err("unknown command"),
    },
    Err(_) => Response::err("json parse error"),
}

// レスポンス serialize
let n = to_slice(&response, &mut out_buf).unwrap();
uart.write_bytes(&out_buf[..n]);
uart.write_byte(b'\n');
```

`serde_json_core` は `serde` の no_std 実装で、ヒープを使わずにスタックバッファへ JSON を書き出す。

---

## 5. AIエージェント拡張

### 5.1 Observe → Reason → Act ループ

従来の OS のメインループは「**割り込み待ち**」が中心だ。

```
Linux プロセスのメインループ:
while true:
    event = wait_for_event()   ← ブロッキング
    handle(event)
```

AI エージェントのメインループは「**能動的な観測**」から始まる:

```
エージェントのメインループ:
while true:
    observations = observe_world()  ← センサを読む
    actions = reason(observations)  ← 何をすべきか判断
    execute(actions)                ← 実行
```

このパターンは **BDI (Belief-Desire-Intention)** エージェントモデルの最も単純な形だ。

```
Belief  (信念)  = 現在の observations
Desire  (欲求)  = ルールの condition が表す「こうあってほしい状態」
Intention (意図) = evaluate() が選んだ actions
```

### 5.2 Tool Registry — AIのデバイスドライバ

LLM が外部ツールを呼ぶ「**Function Calling**」では、ツールを JSON スキーマで記述し、AI が選択して呼び出す。

pico-agent-os の Tool Registry はその組み込み版だ。

```
LLM Function Calling:
  tools: [
    { name: "get_temperature", description: "...", parameters: { ... } }
  ]
  → AI が呼びたい tool を選ぶ
  → ホストが実際の関数を呼ぶ

pico-agent-os Tool Registry:
  tools.register(Tool {
    id: 0, name: "temp",
    sense: fn(id, ts) -> Observation,   // 「センサ読み取り」
    act:   fn(action) -> bool,           // 「アクチュエータ操作」
  })
  → ルールエンジンが action を選ぶ
  → tools.dispatch() が実際の関数を呼ぶ
```

ここでの `sense` / `act` の分離は LLM の「**read tool**」と「**write tool**」の分離に対応する。

### 5.3 Rule Engine — オンデバイス推論

外部 AI（LLM）なしでエージェントとして振る舞うには、デバイス上での判断機構が必要だ。ルールエンジンがその役割を果たす。

#### ルールの構造 (`kernel/src/rule.rs`)

```rust
pub struct Rule {
    pub priority: u8,           // 評価優先度 (高いほど先)
    pub condition: Condition,   // いつ発火するか
    pub action: Action,         // 何をするか
    pub cooldown_ms: u64,       // 最低でも何ms待つか
    pub last_fired_ms: u64,     // 前回発火時刻 (自動更新)
}
```

#### 条件言語

```rust
pub enum Condition {
    GreaterThan { source: u8, threshold: i32 },  // センサ値 > 閾値
    LessThan    { source: u8, threshold: i32 },  // センサ値 < 閾値
    Equals      { source: u8, expected: Value }, // センサ値 == 期待値
    Always,                                       // 常に真
}
```

意図的にシンプルに保った。3つの比較演算子で「温度が高い/低い」「LED が ON/OFF」などの基本的な条件を表現でき、ルールを組み合わせれば複雑な振る舞いも実現できる。

#### LED 点滅の実装例

「LED を 500ms ごとに点滅させる」は、2つのルールで実現している:

```rust
// Rule A: LED が OFF のとき → ON にする (500ms クールダウン)
Rule {
    condition: Condition::Equals { source: 1, expected: Value::Bool(false) },
    action: Action { target: 1, command: Command::SetHigh },
    cooldown_ms: 500,
    last_fired_ms: 0,
}

// Rule B: LED が ON のとき → OFF にする (500ms クールダウン、250ms オフセット)
Rule {
    condition: Condition::Equals { source: 1, expected: Value::Bool(true) },
    action: Action { target: 1, command: Command::SetLow },
    cooldown_ms: 500,
    last_fired_ms: 250,  // ← Rule A と同時発火を避けるオフセット
}
```

```
t=0ms:    LED=OFF → Rule A 発火 → LED=ON,  A.last_fired=0
t=500ms:  LED=ON  → Rule B 発火 → LED=OFF, B.last_fired=500
t=1000ms: LED=OFF → Rule A 発火 → LED=ON,  A.last_fired=1000
...
```

これは OSの **タイマー割り込みによる定期処理** に相当するが、割り込みなしに協調的ループの中で実現している。

---

## 6. プロジェクト構成

```
pico-agent-os/
│
├── Cargo.toml              # ワークスペースルート
├── .cargo/
│   └── config.toml         # ビルドエイリアス、リンカフラグ
├── memory.x                # RP2040 リンカスクリプト (Flash/RAM レイアウト)
│
├── hal/                    # HAL トレイト定義 (no_std, 外部依存なし)
│   └── src/lib.rs          # Hal, OutputPin, InputPin, UartRead/Write,
│                           # Delay, Instant, FlashOps
│
├── kernel/                 # エージェントカーネル (no_std)
│   ├── Cargo.toml          # heapless, serde, serde-json-core
│   └── src/
│       ├── lib.rs          # モジュール再エクスポート
│       ├── observation.rs  # Value, Observation, Action, Command
│       ├── tool.rs         # Tool, ToolRegistry
│       ├── rule.rs         # Condition, Rule, RuleEngine
│       ├── flash_kv.rs     # FlashKv (ログ構造化 KV ストア)
│       ├── protocol.rs     # Request, Response, LineReader
│       └── scheduler.rs    # run_with_kv() メインループ
│
├── pico/                   # RP2040 ファームウェア (no_std)
│   ├── Cargo.toml          # rp2040-hal, rp2040-boot2, usb-device, ...
│   ├── build.rs            # memory.x を OUT_DIR にコピー
│   └── src/main.rs         # PicoHal 実装 + #[entry]
│
└── mac/                    # macOS シミュレータ (std)
    ├── Cargo.toml
    └── src/main.rs         # MacHal 実装 + fn main()
```

---

## 7. ビルド & デプロイ

### 前提条件

```bash
# Rust ツールチェーン
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh

# ARM Cortex-M0+ ターゲット追加
rustup target add thumbv6m-none-eabi

# UF2 変換ツール
cargo install elf2uf2-rs
```

### Mac でのシミュレーション実行

```bash
cargo run --package mac

# 別ターミナルで操作（または stdin に直接入力）
echo '{"cmd":"ping"}'                         # → {"ok":true,"data":"Pong"}
echo '{"cmd":"obs"}'                          # → 現在の観測値 JSON
echo '{"cmd":"put","key":1,"val":{"Int":42}}' # → KV 書き込み
echo '{"cmd":"get","key":1}'                  # → {"ok":true,"data":{"Value":{"Int":42}}}
echo '{"cmd":"rules"}'                        # → 登録済みルール数
```

### Pico へのフラッシュ

```bash
# 1. クロスビルド (Mac 上で実行)
cargo build --package pico --release --target thumbv6m-none-eabi

# 2. ELF → UF2 変換
elf2uf2-rs target/thumbv6m-none-eabi/release/pico-agent pico-agent.uf2

# 3. Pico を BOOTSEL モードにする
#    BOOTSELボタンを押しながら USB を接続 → /dev/sdb1 (または sdc1) として認識

# 4. フラッシュ (pi02 経由の例)
scp pico-agent.uf2 kentaro@pi02.local:/tmp/
ssh kentaro@pi02.local "
  sudo mkdir -p /mnt/pico
  sudo mount /dev/sdb1 /mnt/pico
  sudo cp /tmp/pico-agent.uf2 /mnt/pico/
  sudo umount /mnt/pico
"
# → Pico が自動リブートし、/dev/ttyACM0 として出現
```

### Pico との対話

```bash
ssh kentaro@pi02.local
python3 /tmp/pico_repl.py
# または
stty -F /dev/ttyACM0 115200 raw && cat /dev/ttyACM0
```

---

## 8. JSONプロトコルリファレンス

すべてのメッセージは **改行区切りのJSON**（NDJSON）。

### リクエスト一覧

| コマンド | JSON | 説明 |
|---------|------|------|
| `ping` | `{"cmd":"ping"}` | 疎通確認 |
| `obs` | `{"cmd":"obs"}` | 現在の全センサ観測値を返す |
| `get` | `{"cmd":"get","key":42}` | KV ストアから読み取り |
| `put` | `{"cmd":"put","key":42,"val":{"Int":7}}` | KV ストアへ書き込み |
| `rules` | `{"cmd":"rules"}` | 登録済みルール数を返す |

### レスポンス形式

```json
// 成功
{"ok":true,"data":<payload>}

// エラー
{"ok":false,"error":"<message>"}
```

### ペイロード例

```json
// ping
{"ok":true,"data":"Pong"}

// obs (温度センサ + LED + heartbeat)
{"ok":true,"data":{"Observations":[
  {"source":0,"ts":12345,"val":{"Int":22933}},
  {"source":1,"ts":12345,"val":{"Bool":true}},
  {"source":2,"ts":12345,"val":"None"}
]}}

// get (Int 値)
{"ok":true,"data":{"Value":{"Int":42}}}

// put / delete 成功
{"ok":true}

// rules
{"ok":true,"data":{"Rules":3}}
```

### Value の JSON 表現

| Rust の Value | JSON |
|---------------|------|
| `Value::Bool(true)` | `{"Bool":true}` |
| `Value::Int(42)` | `{"Int":42}` |
| `Value::Float(25000)` | `{"Float":25000}` (× 1000 の固定小数) |
| `Value::Str("hi")` | `{"Str":"hi"}` |
| `Value::None` | `"None"` |

---

## 9. 制約・限界・拡張ポイント

### ハードリミット

| 項目 | 上限 | 定義箇所 |
|------|------|---------|
| ツール数 | 16 | `Vec<Tool, 16>` in `tool.rs` |
| ルール数 | 32 | `Vec<Rule, 32>` in `rule.rs` |
| 1ティックのアクション数 | 16 | `Vec<Action, 16>` in `scheduler.rs` |
| KV キー数 | 64 | `LinearMap<u8, usize, 64>` in `flash_kv.rs` |
| KV 値の最大サイズ | 128 B | encode_value バッファサイズ |
| 文字列最大長 | 32 文字 | `MAX_STR = 32` in `observation.rs` |
| UART 受信バッファ | 256 B | `Vec<u8, 256>` in `protocol.rs` |
| JSON レスポンスバッファ | 512 B | `[u8; 512]` in `scheduler.rs` |
| Flash KV 領域 | 64 KB | `REGION_SECTORS = 16` in HAL |

### 既知の制限

1. **Flash KV のコンパクション未実装** — `write_head` が 64KB を超えたら `KvError::RegionFull` を返す。本番用途ではコンパクション（生きているレコードだけを先頭に詰め直す）が必要。

2. **USB CDC は単純なポーリング** — `delay_ms()` 内でポーリングしているため、長時間の Flash 書き込み中（最大 ~100ms）は USB が応答しなくなる。割り込み駆動に変更すると改善できる。

3. **単コアのみ** — RP2040 は 2 コアだが、本実装ではコア 0 のみ使用。コア 1 を USB ポーリング専用にすることで Flash 操作中の応答性を改善できる。

### 拡張ポイント

| 機能 | 実装方法 |
|------|---------|
| **外部 AI 連携** | `obs` の結果を UART で PC に送り、LLM にルール生成させ `rule` コマンドで追加 |
| **ADC センサ追加** | RP2040 の ADC0〜3 を新しい Tool として登録（`rp_hal::Adc` を追加） |
| **I2C/SPI デバイス** | `act` 関数内で `rp_hal::I2C` や `rp_hal::Spi` を呼び出す新ツール |
| **PWM 出力** | `Command` に `Pwm { duty: u16 }` バリアントを追加し `rp_hal::Pwm` で実装 |
| **条件言語の拡張** | `Condition::And(Box<Condition>, Box<Condition>)` — ただしヒープが必要になる |
| **ルールの動的追加** | `protocol.rs` に `add_rule` コマンドを追加、JSON でルールを受け取り `engine.add()` |
| **Flash コンパクション** | `write_head > REGION_SIZE - 4096` 時に生きているレコードを先頭にコピー |

---

## 依存クレート一覧

| クレート | バージョン | 用途 |
|---------|-----------|------|
| `heapless` | 0.7 | ヒープなしの固定長コレクション |
| `serde` | 1 | シリアライズ/デシリアライズフレームワーク |
| `serde-json-core` | 0.5 | no_std 向け JSON 実装 |
| `rp2040-hal` | 0.10 | RP2040 ハードウェアドライバ |
| `rp2040-boot2` | 0.3 | 第2ステージブートローダ (256B) |
| `cortex-m-rt` | 0.7 | ARM Cortex-M ランタイム・スタートアップ |
| `usb-device` | 0.3 | USB デバイスフレームワーク |
| `usbd-serial` | 0.2 | USB CDC-ACM (仮想シリアルポート) |
| `embedded-hal` | 0.2 | 組み込み HAL 共通トレイト |
| `panic-halt` | 0.2 | パニック時に無限ループ（RP2040 用） |
