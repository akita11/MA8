# MA8 — ES7210 ×2 8ch 同時サンプリング レコーダー（M5Stack Stamp-P4 / ESP32-P4）

ES7210（4ch オーディオADC）を2個使い、**8ch を同時サンプリング**します。取得したデータは次の4通りで取り出せます。

| 出力モード | 内容 |
|---|---|
| **SD** | microSD に 8ch WAV で保存（`/MA8/20261208_093000.WAV` = 録音開始時刻。時刻未設定なら `/MA8/R0001_00.WAV`） |
| **SERIAL** | USB-CDC でバイナリパケットを送信。PC側は [tools/ma8_serial_rx.py](tools/ma8_serial_rx.py) で受信して WAV に保存 |
| **USB AUDIO** | 8ch マイク（UAC2 / High-Speed）として認識される（Windows/macOS/Linux 標準ドライバ）。PC 側は [record_8ch.py](record_8ch.py) や Audacity で録音 |
| **UART DBG** | デバッグ用。全チャンネルを間引いて（4ch: 約 1kHz、8ch: 約 500Hz）、テキスト（CSV）で USB シリアル（ログと同じポート）へ出力。`UART_G43` を定義するとハードウェア UART（921600bps）へ |

| 項目 | 内容 |
|---|---|
| モジュール | M5Stack Stamp-P4（ESP32-P4、PSRAM 32MB、Flash 16MB） |
| フレームワーク | Arduino 3.x（pioarduino、IDF 5.5） |
| 録音形式 | 既定 **48kHz / 24bit / 8ch**（ES7210 の上限） |
| USB Audio | UAC2 / High-Speed（125µs ごとに 1 パケット） |
| SD | 外付け microSD（SDMMC 4bit） |
| 操作 | スイッチ 1 個（長押しで Wi-Fi）+ WS2812 LED、スマホのブラウザ（Wi-Fi）、USB シリアルのコマンド |
| オプション | GPS（時刻合わせ・位置）、IMU（傾き）、スケジュール録音 |

サンプリングレートとビット数は [include/config.h](include/config.h) の `SAMPLE_RATE_HZ` / `SAMPLE_BITS` で設定します（`-D` で platformio.ini から上書きも可）。

## ビルド

```
# 初回は pioarduino 一式を ~/.platformio-pioarduino にダウンロードします（PowerShell から実行）
pio run -t upload                  # チップ rev v3.0 未満（既定）
pio run -e stamp-p4-r3 -t upload   # チップ rev v3.x
pio device monitor
```

- [platformio.ini](platformio.ini) は `core_dir = ~/.platformio-pioarduino` を使います。pioarduino は自分用の PlatformIO フォークを core の Python 環境に入れ、共有パッケージも置き換えるため、通常の `~/.platformio`（他のプロジェクトが使う環境）から切り離しています。
- チップリビジョンは書き込み時に esptool が表示します（`Chip is ESP32-P4 (revision vX.Y)`）。v3.0 以上なら `stamp-p4-r3` を使ってください。
- USB は TinyUSB（`ARDUINO_USB_MODE=0`）で動かし、CDC(Serial) と USB Audio の複合デバイスが **USB2 OTG HS** 側に出ます。基板の USB-C は USB Serial/JTAG で、書き込みと起動ログに使います。
- テスト用ファーム `sd-wifi-test`（[src/test/sd_wifi_test.cpp](src/test/sd_wifi_test.cpp)）: Wi-Fi 拡張モジュール（Stamp-AddOn C6 For P4）と SD カード（SDMMC 4bit / SPI）の両立と、SD の書き込み速度を確認します（`pio run -e sd-wifi-test -t upload`、コマンドは基板の USB-C から）。

---

## 1. 接続設計

### 1.1 構成

```
                    ┌────────────── ESP32-P4 ─────────────────┐
                    │ I2S0 (RX, master, TDM 4slot)            │
 ES7210 A ─SDOUT1──▶│  DIN_A                                  │
 (CH1-4)  ◀─MCLK────│  MCLK  ──┬────────────────────────────▶ ES7210 B MCLK
          ◀─SCLK────│  BCLK  ──┼──┐ (同じパッドを I2S1 の入力にも接続)
          ◀─LRCK────│  LRCK  ──┼──┼───────────────────────▶ ES7210 B SCLK/LRCK
                    │          │  ▼                          │
                    │ I2S1 (RX, slave, TDM 4slot)             │
 ES7210 B ─SDOUT1──▶│  DIN_B                                  │
 (CH5-8)            │                                         │
 A,B ◀──I2C────────▶│  SDA/SCL (100kHz)                       │
                    └─────────────────────────────────────────┘
```

- ESP32 の I2S は、TDM モードでは 1 ポートあたりデータ入力が 1 本しかありません。そこで **I2S0 をマスター**（MCLK/BCLK/LRCK を出力し、ES7210 A のデータを受信）、**I2S1 をスレーブ**（I2S0 と同じ BCLK/LRCK パッドを GPIO マトリクスで入力に引き込み、ES7210 B のデータを受信）にしています。
- 2個の ES7210 は同じ MCLK/SCLK/LRCK で動くため、**サンプリングの瞬間は完全に同期**します。
- ES7210 に渡す LRCK は、GPIO マトリクスで**極性を反転**しています（`ES7210_LRCK_INVERT 1`）。I2S1 は入力側で反転し戻すので、I2S0 と I2S1 のタイミングは揃ったままです。この設定と、スロットの並べ替え `ES7210_SLOT_OF_MIC {0,2,1,3}` の組み合わせで、CH1..4 = A の MIC1..4、CH5..8 = B の MIC1..4 になります（実機で確認済み）。
- 起動時に I2S1 → I2S0 の順で開始し、2つのポートが同じフレームから取り込みを始めるようにしています（詳細と確認方法は「4. 同期の確認」を参照）。
- I2S のクロック源は **APLL** です。チップ rev v3.0 未満では既定のクロック源が XTAL（40MHz）になり、48kHz・32bit スロットのスレーブに必要な 49.152MHz（BCLK の 8 倍）に届かないためです。マスターは同じ APLL を分周して、MCLK をちょうど 24.576MHz にします。
- ES7210 は I2C スレーブとして設定します（TDM、I2S フォーマット）。MCLK は 16bit のとき 256·Fs、24/32bit（スロット 32bit）のとき 512·Fs です（IDF 5 の TDM ドライバは MCLK/BCLK が 2 以下だと MCLK 倍率を自動で変えるため、ES7210 の設定とずれないように先に合わせています）。

### 1.2 ピン割り当て

| 信号 | 方向 | ES7210 ピン | Stamp-P4 |
|---|---|---|---|
| MCLK | ESP → A, B | 5 MCLK | **G0**（LPG0） |
| BCLK (SCLK) | ESP → A, B | 9 SCLK | **G35** |
| LRCK | ESP → A, B | 10 LRCK | **G38** |
| DIN_A | A → ESP | 11 SDOUT1/TDMOUT (A) | **G17** |
| DIN_B | B → ESP | 11 SDOUT1/TDMOUT (B) | **G19** |
| SDA | 双方向 | 3 CDATA | **G26**（IMU と共用） |
| SCL | ESP → A, B | 4 CCLK | **G27**（IMU と共用） |
| UART DBG TX | ESP → PC | — | **G37** |
| 3.3V | 電源 | VDDP/VDDD/VDDA/VDDM | 3V3 |
| GND | | GNDD/GNDA/PGND | GND |
| microSD | | — | 外付け SDMMC 4bit：CLK=**G12**, CMD=**G10**, D0=**G8**, D1=**G1**, D2=**G21**, D3=**G23** |
| USB（Audio + CDC） | | — | **USB2_HOST_DP / USB2_HOST_DM**（底面パッド）→ 外付け USB コネクタ |
| GPS（Grove UART） | GPS → ESP | — | **G15**（LPG15、GPS の TXD を受ける） |
| GPS（Grove UART、任意） | ESP → GPS | — | **G14**（LPG14、SMT パッド。GPS へ設定コマンドを送るときだけ） |
| IMU（Grove I2C） | | — | **G26 / G27**（ES7210 と同じ I2C バス、MPU6886 = 0x68） |
| スイッチ | SW → GND | — | **G16**（SMT パッド、内部プルアップ） |
| WS2812 LED | ESP → LED DIN | — | **G18**（SMT パッド） |
| GPS 電源スイッチ | ESP → スイッチの EN | — | **G20**（SMT パッド。GPS の 5V を入り切りするロードスイッチ／P-MOSFET の制御。H = ON） |
| Wi-Fi（Stamp-AddOn C6 For P4） | | — | 専用 20 ピン BTB コネクタ（SDIO：CLK=G43, CMD=G44, D0〜D3=G45〜G48, RESET=G42） |

**注意**
- 外部信号には、できるだけ **2.54mm DIP ピン**（G0, G1, G8, G10, G12, G15, G17, G19, G21, G23, G26, G27, G35, G37, G38 の 15 本）を使います。DIP ピンはすべて使用中です。例外は GPS の TX（G14、任意）、スイッチ（G16）、LED（G18）、GPS 電源スイッチ（G20）、USB HS の D+/D- の2本と、Wi-Fi 拡張モジュールの BTB コネクタです。
- **GPS の電源スイッチ（省電力）**: GPS ユニットの Grove 5V を、G20 で制御するロードスイッチ（例: TPS22918 など EN が H で ON のもの。ハイサイドの P-MOSFET なら NPN／N-MOSFET でゲートを引く回路）を通して給電します。測定のとき以外は切ります（GPS は 30mA 前後流れるので、1 時間に 1 回・約 1 分の測定なら平均は 1mA 以下になります）。電源を切っている間は、G14/G15 を入力（ハイインピーダンス）にして、UART の線から GPS に電流が流れ込まないようにしています。スイッチを付けない場合は `PIN_GPS_PWR` を -1 にします（GPS は常時 ON。下の `GPS_STANDBY_CMD` も参照）。
- **スイッチと LED**: スイッチは G16 と GND の間につなぎます（プルアップは内部）。WS2812 は 5V 給電、DIN を G18 へ（3.3V のデータで動かない個体があるときは、レベル変換するか LED の電源を 3.3〜4V 程度にします）。
- **GPS / IMU（Grove）**: GPS（M5Stack GPS Unit v1.1、NMEA）は UART で、GPS の TXD を G15 に、GPS の RXD を G14 につなぎます（G14 は GPS の設定を変えるときだけ必要）。IMU（M5Stack 6-Axis IMU Unit、MPU6886）は ES7210 と同じ I2C バス（G26/G27）につなぎます。Grove の電源は 5V、GND は共通にします。Grove ケーブルが長いと ES7210 の I2C が不安定になることがあるので、短めにしてください。
- **USB HS（UAC2 / CDC）の配線**: 底面のスタンプパッド `USB2 HOST_DP`（D+）と `USB2 HOST_DM`（D−）を、外付けの USB コネクタ（USB-C ブレークアウトなど）の D+/D− へつなぎ、GND も共通にします。
  - 480Mbps の差動信号なので、**配線はできるだけ短く（数 cm 以内）、D+/D− をより合わせるか平行・等長**にしてください。長いジャンパ線では HS で接続できないことがあります。
  - コネクタの VBUS（+5V）は **5VIN パッド（VIN）** へつなぐのがおすすめです。VIN と基板 USB-C の 5V（`5V_USB_IN`）は、それぞれ理想ダイオード CH213K を通って `SYS_5V` で合流するので、USB-C と HS を同時に挿しても互いに逆流しません。
  - **VBUS パッド（`5V_USB_IN`）** につないでも給電できますが、このネットは基板 USB-C の VBUS と同じで、間には過電圧保護 IC（AW32901）しかありません。その場合は USB-C と同時に挿さないでください（HS 側の 5V には過電圧保護も効きません）。
  - ESP32-P4 の HS デバイスは VBUS 検出を使っていないので、VBUS は給電のためだけの配線です。
- **基板の USB-C は USB Serial/JTAG（G24/G25、Full-Speed）** です。書き込みと起動ログ、コマンド入力に使えます。HS 側をつながなくても立ち上げ確認ができます。
- ストラップピンや特殊なピンには、ESP32 からの出力だけを割り当てています。ES7210 の入力はハイインピーダンスなので、起動時のストラップ値は変わりません。
  - **G35**: BOOT ストラップで、基板に 10k のプルアップがあります → BCLK
  - **G38**: U0RXD → LRCK
  - **G37**: U0TXD → デバッグ UART の TX。リセット直後は ROM と IDF のブートログ（115200bps）が出ます。クラッシュ時のパニック出力もここに出ます。
  - これらのピンに外付けのプルダウンは付けないでください。
- **G26/G27** は USB Full-Speed OTG の PHY パッドです（USB としては使っていません）。速度の低い I2C に割り当てています。
- **microSD**: レベル変換バッファのない、SD バス（4bit）で使えるソケットを使ってください。CMD と D0〜D3 は 10kΩ で 3.3V にプルアップし、カードは 3.3V で給電します。
- **Wi-Fi 拡張モジュールと SD**: ESP32-P4 の SDMMC コントローラは 1 つで、Wi-Fi（SDIO）と SD カード（SDMMC 4bit）の両方が使います。**SD と Wi-Fi は同時に使いません**（Wi-Fi は録音していないときだけ使う）。
- MIPI CSI コネクタ（将来のカメラ用）は I2C に LPG9 / LPG11 を使います。MA8 の割り当てとは重なりません。
- Stamp-P4 にはユーザー用のボタンや LED がないので、外付けのスイッチ（G16）と WS2812（G18）を使います（「3. 操作」参照）。

### 1.3 ES7210 周辺回路（各チップ共通）

| ピン | 接続 |
|---|---|
| AD0 / AD1 | **A: AD0=GND, AD1=GND → 0x40**、**B: AD0=3.3V, AD1=GND → 0x41** |
| VDDP, VDDD | 3.3V（各ピンに 0.1µF、近くに 10µF） |
| VDDA, VDDM | 3.3V（できればアナログ専用 LDO またはフェライトビーズ + 10µF/0.1µF で分離） |
| REFP12/REFQ12, REFP34/REFQ34, REFQM | データシートのアプリケーション回路どおりのコンデンサを GNDA へ |
| MICBIAS12, MICBIAS34 | 1µF 程度で GNDA へ。マイクのバイアス電源 |
| MIC1P/N 〜 MIC4P/N | マイク入力（ECM: 2.2kΩ 負荷 + 1µF カップリング、擬似差動） |
| SDOUT2/TDMIN, INT, DMIC_CLK | 未接続 |
| GNDD / GNDA / PGND | GNDA と GNDD はチップ直下で1点接続 |

- MCLK/BCLK/LRCK は2チップに分岐します。配線は短くし、ESP32 の出力側に 22〜33Ω の直列抵抗を入れると反射が抑えられます。
- I2C は 4.7kΩ で 3.3V にプルアップします（モジュール側にプルアップがあれば不要）。
- MICBIAS の電圧（`MIC_BIAS_MV`）と PGA ゲイン（`MIC_GAIN_DB`）は config.h で設定します。

## 2. 設定（include/config.h）

| 定義 | 既定値 | 内容 |
|---|---|---|
| `SAMPLE_RATE_HZ` | 48000 | 8000〜48000 |
| `SAMPLE_BITS` | 24 | 16 / 24（3バイトに詰める）/ 32 |
| `DEFAULT_OUT_MODE` | `OUT_MODE_USB_AUDIO` | 起動時のモード |
| `MIC_GAIN_DB` | 30 | PGA ゲイン 0〜37.5dB |
| `MIC_BIAS_MV` | 2870 | MICBIAS 電圧 |
| `FILE_SPLIT_SEC` | 600 | WAV ファイルを分割する間隔（秒） |
| `SD_MMC_KHZ` | 20000 | SD クロック（SDMMC 4bit） |
| `DEBUG_CH` | `NUM_CH` | UART DBG で 1 行に出すチャンネル数（8ch ビルドでは 8。4 にすると `DEBUG_CH_FIRST` から 4ch） |
| `DEBUG_RATE_HZ` | 4ch: 1000 / 8ch: 500 | UART DBG の出力レート。ES7210 は `SAMPLE_RATE_HZ`（8kHz 以上）で動かし、`SAMPLE_RATE_HZ / DEBUG_RATE_HZ` 個ごとに 1 行出す。通信速度に収まらない設定はビルドエラーになる |
| `DEBUG_AVERAGE` | 1 | 1: 間引く区間の平均／0: N 個ごとに 1 サンプル／2: 区間のピーク（絶対値の最大。マイクが反応しているかを見るのに便利） |
| `DEBUG_CH_FIRST` | 0 | `DEBUG_CH` を 4 にしたときの先頭（0: CH1-4、4: CH5-8） |
| `OUT_MODE_DEBUG_UART_PEAK` | 定義済み | 定義すると UART DBG は、`DEBUG_PEAK_MS`（500ms）ごとに各チャンネルのその区間の振幅（最大値 − 最小値）を 1 行で出す（`CH1pp,CH2pp,...`）。`DEBUG_RATE_HZ` と `DEBUG_AVERAGE` は使わない |
| `UART_G43` | 未定義 | 未定義: UART DBG を USB シリアル（ログと同じポート）へ出す／定義: ハードウェア UART（TX ピンは `PIN_DEBUG_UART_TX` = G37）へ出す |
| `DEBUG_UART_BAUD` | 921600 | `UART_G43` のときの UART DBG の通信速度 |
| `SINGLE_ES7210` | 未定義 | 定義すると ES7210 A だけを使う 4ch のテスト用ビルド（I2S1・ES7210 B は使わない） |
| `USE_GPS` | 1 | 0 にすると GPS を使わない（時刻はスマホから設定） |
| `USE_IMU` | 1 | 0 にすると IMU を使わない |
| `GPS_BAUD` | 115200 | GPS Unit v1.1 の速度。NMEA が届かないときは 9600（v1.0）も自動で試す |
| `SENSOR_INTERVAL_SEC` | 3600 | GPS 測位・時刻合わせと IMU 測定の間隔 |
| `GPS_FIX_TIMEOUT_SEC` / `GPS_RETRY_SEC` | 600 / 300 | 測位を待つ上限／GPS の時刻がまだないときに測位に失敗した後の再試行間隔 |
| `PIN_GPS_PWR` | 20 | GPS 電源スイッチの制御ピン（-1: スイッチなし、GPS は常時 ON）。`GPS_PWR_ON_LEVEL`（HIGH）で ON |
| `GPS_STANDBY_CMD` | 0 | 1 にすると、電源スイッチがなくても、測定後に GPS へ CASIC の待機コマンド `$PCAS12,<秒>` を送り、次の測定の `GPS_WAKE_LEAD_SEC`（120 秒）前に自分で起きるようにする（測定開始時には `$PCAS10,0` ホットスタートを送る）。G14 → GPS RXD の配線が必要。AT6668 で効くかは未確認 |
| `TIME_ZONE` | `"JST-9"` | ファイル名とスケジュールの現地時刻（POSIX TZ 形式） |
| `SW_DEBUG_ACTIONS` | 定義済み | 定義すると、クリックで SD 録音の開始/停止、ダブルクリックで GPS/IMU 取得 |
| `SW_LONG_MS` / `SW_DOUBLE_MS` | 2000 / 400 | 長押しの時間／ダブルクリックの間隔 |
| `LED_BRIGHTNESS` | 40 | LED の明るさ（0〜255） |
| `WIFI_AP_PASS` | `"ma8setup"` | Wi-Fi アクセスポイントのパスワード |
| `WIFI_IDLE_OFF_MIN` | 10 | ブラウザからのアクセスがこの時間（分）ないと Wi-Fi を切る |
| `SCHED_MAX` | 8 | スケジュールの登録数 |

データレートは `Fs × 8ch × バイト数` です（32kHz/16bit で 512 kB/s、48kHz/16bit で 768 kB/s、48kHz/24bit で 1152 kB/s）。

**USB Audio（UAC2 / High-Speed）**: 8ch・48kHz・32bit まで使えます。Windows の UAC2 ドライバ（usbaudio2）で開けるように、パケット間隔は 125µs（`bInterval = 1`、48kHz で 1 パケット 6 フレーム）、チャンネル配置は 7.1 サラウンド（`bmChannelConfig = 0x63F`、PortAudio が 8ch に要求する配置）にしています。

## 3. 操作

**スイッチ（G16）**

| 操作 | 動作 |
|---|---|
| 長押し（2 秒） | Wi-Fi の開始／終了（スマホからのスケジュール設定、GPS/IMU の確認） |
| クリック（`SW_DEBUG_ACTIONS` のとき） | SD 録音の開始／停止。停止すると録音前のモード（USB AUDIO など）に戻る |
| ダブルクリック（`SW_DEBUG_ACTIONS` のとき） | GPS 測位・時刻合わせと IMU 測定を今すぐ行う |

**LED（WS2812、G18）**: 優先度の高い順に次のとおりです。

| 色 | 状態 |
|---|---|
| マゼンタの速い点滅（3 秒） | エラー（SD に書けない、Wi-Fi を開始できないなど） |
| 黄色の点滅（ほかの色と交互） | GPS / IMU の取得中 |
| 青 | Wi-Fi 有効（SD は使わないので録音しない） |
| 赤 | SD 録音中 |
| 紫 | SERIAL / UART DBG の出力中 |
| シアン | USB AUDIO で PC へ送信中 |
| 緑 | 待機中（時刻は設定済み） |
| オレンジ | 待機中（時刻が未設定。GPS 待ち。この間はスケジュール録音しない） |
| 白 | 起動中（ES7210 の初期化を再試行している間も白のまま） |

**時刻（GPS）**: 起動の約 2 秒後と、その後 `SENSOR_INTERVAL_SEC`（1 時間）ごとに IMU を測ってから GPS の測位を待ちます。有効な RMC を `GPS_SETTLE_FIXES`（3）回受けたら、その時刻（UTC）で時計を合わせ、位置を記録します。GPS の時刻がまだないうちに失敗したときは 5 分後に再試行します。時計は UTC で動かし、ファイル名とスケジュールには `TIME_ZONE`（JST）の現地時刻を使います。時計はソフトウェアリセットでは保たれますが、電源を切ると消えます（起動後に GPS で合わせ直します）。GPS を使わないとき（`USE_GPS 0`）や GPS の時刻がないときは、スマホの画面の「スマホの時刻を設定」で合わせられます。

**省電力**: GPS と IMU は、測定するとき以外は低電力にしています。
- IMU（MPU6886）: 測定のときだけスリープから起こし（約 0.2 秒）、終わるとすぐスリープに戻します。ジャイロは使わないので止めています。スマホの画面を開いている間だけは、表示のために 2 秒ごとに測ります。
- GPS: 測定の開始で電源を入れ、測位できたら（または `GPS_FIX_TIMEOUT_SEC` で諦めたら）切ります。電源を切ると衛星の情報が消えるので、毎回コールドスタート（見通しのよい所で 30 秒〜1 分程度）になります。スマホの画面の GPS 欄には、電源を切っている間は前回の測定結果と次の測定までの時間を出します。
- `USE_GPS 0` で電源スイッチがあるときは、GPS の電源を切ったままにします。

**GPS / IMU の記録**: 測るたびに `/MA8/SENSORS.CSV` へ 1 行追記します（時刻、時刻ソース、緯度・経度・高度・衛星数・HDOP、ピッチ・ロール・傾き・加速度・温度）。Wi-Fi 中と SD カードがないときは記録しません。WAV ファイルの LIST/INFO チャンクにも、録音開始時刻（`ICRD`、例 `2026-12-08T09:30:00+0900`）と、設定・時刻ソース・直近の GPS 位置・IMU の傾き（`ICMT`）を書きます。

**録音ファイル名**: ファイルの先頭サンプルの時刻（現地時刻）を名前にします（`/MA8/20261208_093000.WAV`）。`FILE_SPLIT_SEC`（600 秒）ごとに分割したファイルは、開始時刻 + 600 秒 × n をサンプル数で数えた時刻になります（録音中に GPS で時計を合わせても名前はずれない）。時刻が未設定のときは従来どおり `/MA8/R0001_00.WAV` です。

**Wi-Fi とスマホの画面**: スイッチを長押しすると Wi-Fi 拡張モジュール（Stamp-AddOn C6 For P4）でアクセスポイントを開きます。

1. スマホで Wi-Fi「**MA8-xxxx**」（xxxx は MAC アドレスの末尾）に、パスワード `ma8setup` でつなぐ
2. ブラウザで **http://192.168.4.1/** を開く
3. 状態（時刻・録音・次の予約）、GPS（緯度経度・高度・衛星数・最終時刻合わせ）、IMU（ピッチ・ロール・傾き。2 秒ごとに測り直す）を確認、スケジュールを編集して「保存」
4. 「Wi-Fi を終了」かスイッチの長押しで終了。アクセスが `WIFI_IDLE_OFF_MIN`（10 分）ないときも自動で終了

- SD カードと Wi-Fi は ESP32-P4 の SDMMC コントローラを共有するので、Wi-Fi の間は SD をアンマウントし、録音は止めます（スケジュールの時間帯なら Wi-Fi 終了後に再開）。USB AUDIO は Wi-Fi 中も使えます。
- Wi-Fi を切った後に SD をマウントできないとき（コントローラが解放されない場合）は、自動で再起動します。時計とスケジュールは再起動しても消えません。

**スケジュール録音**: 最大 8 件。各件に「有効」「曜日」「開始時刻（現地）」「長さ（分）」を設定し、全体の「スケジュール録音を有効にする」をオンにします。設定は NVS（フラッシュ）に保存され、電源を切っても消えません。

- 時間帯に入ると、SD モードに切り替えて録音を始め、時間帯が終わると止めて元のモード（USB AUDIO など）に戻ります。日付をまたぐ時間帯は、開始する日の曜日で指定します。
- 時間帯の中でスイッチや `x` で止めた場合は、その時間帯が終わるまで再開しません。SD カードがないなどで始められないときは 60 秒ごとに再試行します。
- 時刻が未設定（LED がオレンジ）の間は動きません。
- USB シリアルからも設定できます: `p1:1,62,300,90;1,65,1080,60` + 改行（有効, 曜日ビット, 開始［分］, 長さ［分］; …。曜日ビットは bit0 = 日 〜 bit6 = 土、62 = 月〜金、65 = 土日、127 = 毎日。この例は「平日 5:00 から 90 分」と「土日 18:00 から 60 分」）。

**USB シリアルのコマンド**

1文字のコマンドを送ります（改行は不要）。基板の USB-C（USB Serial/JTAG）と USB HS 側の CDC のどちらからでも受け付けます。ログも両方に出ます。

| コマンド | 動作 |
|---|---|
| `r` | SD モードに切り替えて録音開始（`x` で止めると元のモードに戻る） |
| `s` | SERIAL モードに切り替えて送信開始 |
| `u` | USB AUDIO モードに切り替え（録音アプリが入力を開くとデータが流れる） |
| `d` | UART DBG モードに切り替えて出力開始 |
| `x` | 停止 |
| `i` | 情報を JSON で返す（停止中のみ） |
| `l` | モード・状態と、各チャンネルのピークレベル（dBFS）を1行で返す。`drop`: リングバッファがあふれて捨てたフレーム数、`ur`: USB Audio で送るデータが足りなかったパケット数、`pk`: USB Audio で送ったパケット数（1 秒に約 8000 増えれば正常） |
| `R` | ES7210 A/B のレジスタ REG00〜4F を16進で表示し、MA8 が書き込んだ値と照合する（違う値には `*` を付け、最後に `all written registers ok` または `MISMATCH` を表示）。読めないレジスタは `--`。SERIAL で送信している間は無視する |
| `S` | ES7210 の I2C バスをスキャンし、応答したアドレスを表示する（ES7210 A = 0x40、B = 0x41 が出れば配線は正常）。SERIAL で送信している間は無視する |
| `C` | 前回の起動がどう終わったか（リセット要因）を表示する。クラッシュの詳細は G37（UART0、115200 baud）に出るパニック出力を見る。SERIAL で送信している間は無視する |
| `g24` + 改行 | ゲインを 24dB に設定 |
| `t` | 時刻（ソース）、GPS、IMU、スケジュール、Wi-Fi の状態を表示 |
| `a` | GPS 測位・時刻合わせと IMU 測定を今すぐ行う |
| `n` | GPS の NMEA をそのまま基板の USB-C へ出す／止める（GPS の配線確認用） |
| `w` | Wi-Fi の開始／終了（スイッチの長押しと同じ） |
| `p1:…` + 改行 | スケジュールを設定（上の「スケジュール録音」参照）。`p0:` で無効・全削除 |

`R` / `S` / `C` は、ES7210 の初期化に失敗して再試行している間も使えます。

**I2C の初期化**: 起動時に ES7210 の設定手順を 1 ステップずつ USB シリアルへログ出力します（probe、reset、HPF、clock、TDM format … と、設定したレジスタを読み戻して確認する verify）。応答がないときはバス上のアドレスを一覧で出します。失敗したら `I2C_RETRY_MS`（1 秒）ごとに I2C バスを開き直し、成功するまで繰り返します。I2S やバッファの初期化に失敗したときは、その箇所をログに出します。

**SERIAL モード（PC側）**

```
pip install pyserial numpy
python tools/ma8_serial_rx.py COM5 -t 10 -o rec.wav
```

USB HS 側の CDC の COM ポートを指定してください（基板の USB-C 側ではありません）。

**UART DBG モード**: ES7210 の動作確認用です。出力先は次のとおりです。
- 既定（`UART_G43` 未定義）: 初期化ログと同じ USB シリアルに出します（HS 側 CDC と基板の USB-C の両方）。`pio device monitor` でそのまま見られます。ログの行が混ざることがあります。
- `UART_G43` を定義したとき: USB-UART 変換器の RX を G37 につなぎ（GND も共通に）、921600bps で開きます。

開始すると、最初にラベル行（`CH1,CH2,...,CH8`、4ch ビルドでは `CH1,...,CH4`）を出し、その後は 1 行ごとに全チャンネルの値（SAMPLE_BITS 単位の整数）を出します。Arduino IDE のシリアルプロッタなどでそのまま波形を見られます。ES7210 は 8kHz 未満では動かないため、サンプリングは `SAMPLE_RATE_HZ` のまま行い、出力だけを間引いています。

**USB AUDIO モード**: 「MA8 8ch Microphone」（`SINGLE_ES7210` のときは 4ch）として認識されます。録音アプリが入力を開いている間だけデータを流します。

```
python record_8ch.py --list
python record_8ch.py -d <WASAPIのMA8の番号> -t 10 -r 48000 -b 24 --exclusive
```

- Audacity で 8ch を録るときは、ホストを「Windows WASAPI」、録音チャネルを 8、プロジェクトのサンプリング周波数を 48000Hz にします。

## 4. 同期の確認

起動ログ（シリアルモニタ）に次の行が出ます。

```
BCLK stops while I2S0 stopped: yes (A/B start alignment guaranteed)
```

`no` と表示された場合は、A/B の取り込み開始が1フレームずれている可能性があります。その場合は、A の MIC1 と B の MIC1 に同じ音を入れて、次のコマンドで確認してください。

```
python tools/ma8_serial_rx.py COM5 -t 3 --sync-check
```

`CH5 delay vs CH1 = 0 samples` と表示されれば揃っています。

## 5. ファイル構成

```
platformio.ini            ビルド設定（pioarduino、core_dir 分離）。env: stamp-p4 / stamp-p4-r3 / sd-wifi-test
variants/m5stack_stamp_p4/pins_arduino.h   Stamp-P4 用 Arduino バリアント
include/config.h          設定（#define）、ピン割り当て
src/main.cpp              コマンド、モード管理、SD/シリアル/デバッグ UART 出力、時刻、GPS/IMU 測定、
                          スケジュール録音、Wi-Fi の切り替え、スイッチ/LED の動作
src/gps.*                 GPS（NMEA の RMC/GGA を解析）
src/imu.*                 IMU（MPU6886、加速度の平均から傾き）
src/schedule.*            スケジュール（NVS に保存、時間帯の判定）
src/web_ui.*              Wi-Fi アクセスポイントとスマホ用の画面（WebServer）
src/ui_io.*               スイッチ（クリック/ダブルクリック/長押し）と WS2812 LED（FastLED）
src/capture.h             I2S0/I2S1 TDM 受信 → 8ch フレーム化 → リングバッファ
src/p4/capture.cpp          実装（driver/i2s_tdm.h、APLL）
src/usb_audio.h           USB Audio マイク（TinyUSB アプリケーションクラスドライバ）
src/p4/usb_audio.cpp        実装（UAC2、High-Speed）
src/es7210.*              ES7210 レジスタ設定（I2C: Wire）
src/serial_stream.*       バイナリパケット送信
src/wav_writer.*          WAV 書き込み
src/ringbuf.h             SPSC リングバッファ
src/test/sd_wifi_test.cpp テスト用ファーム（Wi-Fi 拡張モジュール + SD の両立、SD の速度）
record_8ch.py             USB Audio 録音スクリプト（Windows / PortAudio）
tools/ma8_serial_rx.py    SERIAL モードの PC 受信スクリプト
```

StampS3（M5Capsule）版は 2026-12 に削除しました。必要なときは git の履歴（コミット `9820f23` 以前）を参照してください。
