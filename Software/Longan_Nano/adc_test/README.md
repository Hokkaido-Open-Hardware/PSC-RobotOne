# Longan Nano 3ch ADC テスト

Sipeed Longan Nano（GD32VF103CBT6）で PA0 → PA3 → PA4 を 12 bit で順次変換します。
[既存の UART シェル](../shell/)を基にした独立した Rust `no_std` プロジェクトです。
外部 crate、OS、ヒープは使いません。起動時は赤色 LED を消灯し、PWM 出力は常に無効です。

## ピン配置と配線

電源を切り、[ピン配置図](../../../Docs/Images/Longan-nano_PINOUT.svg)と基板のシルク印刷を照合して配線します。
P2、P3 の番号は [Nuclei SDK 掲載の Longan Nano 回路図](https://doc.nucleisys.com/nuclei_sdk/_images/sipeed_longan_nano_schematic.png)の表記です。
基板上では A0、A3、A4 の表示を目印にしてください。

| 順序・用途 | 基板の端子 | 回路図 | MCU 機能 | 接続先 |
| --- | --- | --- | --- | --- |
| 1 | A0 / PA0 | P3-14 | ADC0 IN0 | アナログ信号 1 |
| 2 | A3 / PA3 | P3-11 | ADC0 IN3 | アナログ信号 2 |
| 3 | A4 / PA4 | P3-9 | ADC0 IN4 | アナログ信号 3 |
| 送信 | PA9 | P2-2 | USART0 TX | USB-UART の RXD |
| 受信 | PA10 | P2-3 | USART0 RX | USB-UART の TXD |
| 共通 GND | GND | P2-1 など | GND | 信号源 3 系統と USB-UART の GND |

回路図の U2 から P3 までを確認し、基板上の周辺回路に接続されていない 3 本を選びました。
RGB LED（PC13、PA1、PA2）、LCD（PA5、PA7、PB0～PB2）、microSD（PB12～PB15）、
USB（PA11、PA12）、JTAG（PA13～PA15、PB3）、USART0（PA9、PA10）と重複しません。
PA4 はピン配置図で DAC_OUT0 と表示されていますが、
[GD32VF103 データシートの表 2-6](https://www.gd32mcu.com/data/documents/datasheet/GD32VF103_Datasheet_Rev1.7.pdf#page=30)
で ADC01_IN4 も確認できます。DAC と SPI0_NSS は使用しません。

- USB-C から給電します。USB-UART は **3.3 V ロジック**を使い、変換器の VCC は接続しません。
- 入力範囲は **GND～VDDA（公称 3.3 V）** です。負電圧、5 V、モーターの相線は直接接続しないでください。
  電流センサーを使う場合は、出力がこの範囲内に収まるようにします。未使用の入力は GND へ接続します。
- 動作確認には、PA0 を GND、PA3 を 10 kΩ 可変抵抗の中央端子、PA4 を基板の 3V3 に接続します。
  可変抵抗の両端は基板の GND と 3V3 に接続します。外部信号源はこのとき外しておきます。

## ビルド・書き込み

Ubuntu と rustup の stable を想定しています。Rust の導入は [led_blink の手順](../led_blink/README.md)を参照してください。

```sh
cd Software/Longan_Nano/adc_test
sudo apt install build-essential binutils-riscv64-unknown-elf dfu-util picocom
rustup target add riscv32imac-unknown-none-elf
make
make size
make test
```

`make` は `target/riscv32imac-unknown-none-elf/release/adc_test`（ELF）と `firmware.bin` を生成します。
`make test` は模擬 ADC・タイマー・UART を使うホストテストです。
`make disasm` で逆アセンブル結果を `firmware.disasm` に出力し、`make clean` で生成物を削除できます。

1. BOOT を押しながら RESET を押して離し、続いて BOOT を離します。
2. `sudo dfu-util -d 28e9:0189 -l` で対象基板と `alt=0` を確認します。
3. このディレクトリで `make flash` を実行します。Flash の `0x08000000` から既存のファームウェアを上書きします。
4. 必要なら BOOT を離して RESET を押します。

## 操作と確認

端末は **115200 bps、8N1、フロー制御なし、ローカルエコーなし** に設定します。
デバイス名は使用する USB-UART に合わせて変更します。

```sh
picocom -b 115200 -d 8 -y n -p 1 -f n /dev/ttyUSB0
```

Enter で `PSC-MCU>` が表示されます。既存の `help`、`info`、`led`、`uptime`、`reboot` も使えます。

| コマンド | 動作 |
| --- | --- |
| `adc_read` | 3ch を 1 回測定し、各ピンの生値（0～4095）と換算電圧を表示 |
| `adc_stream 100` | 10 ms ごとに 3ch を測定し、1 行ずつ表示。引数は 1～200 Hz の整数 |
| `adc_stop` | 連続測定を停止し、表示できなかった組数とプロンプトを表示 |
| `adc_bench` | 連続測定を停止した状態で ADC と UART を別々に計測 |

可変抵抗を中央付近にしたときの表示例です。

```text
PSC-MCU> adc_read
PA0=0(0.000V) PA3=2048(1.650V) PA4=4095(3.300V)
```

`adc_stream 100` で可変抵抗を回し、PA3 だけが追従することを確認します。
**連続測定中は入力のエコーを止めます。** 測定行が流れている状態で `adc_stop` と入力し Enter を押してください。
`stopped: 0 dropped` なら、予定した全組を表示できています。

- 電圧は `raw × VREF_MV / 4095` を最も近い mV に丸めた値です。基準は VDDA 公称 3300 mV とし、
  実測値で補正する場合は [src/measurement.rs](src/measurement.rs) の `VREF_MV` を変更します。
- 27 MHz のシステムタイマーで次回の予定時刻を管理します。送信中も変換し、送信が間に合わない組は表示を省きます。
  過ぎた周期をまとめて再測定することはありません。`dropped` は未表示の組と過ぎた周期の合計です。
  8N1 で 1 行最大 52 バイトのため、200 Hz で 10,400 バイト/秒となり、UART の公称 11,520 バイト/秒に収まります。

## ADC 設定とベンチマーク

[src/board/adc.rs](src/board/adc.rs) で ADC0 を有効にして 10 µs 待ち、RSTCLB、CLB の順に設定し、
それぞれハードウェアがビットをクリアするまで待ちます。キャリブレーションの各段階は 10 ms、変換は 100 µs でタイムアウトします。
タイムアウトや DMA エラー時はチャネルの取り違えを防ぐため以後の取得を停止します。接続や電源を確認後、`reboot` で再初期化します。

ADC クロックは APB2 の 108 MHz を 8 分周した 13.5 MHz です。1 トリガーで 3ch をスキャンし、
DMA0 CH0 が ADC_RDATA から SRAM へ順に転送します。設定上の変換時間は 1ch あたり
`(28.5 + 12.5) / 13.5 MHz ≈ 3.04 µs`、3ch で約 9.11 µs です。
設定根拠は [GD32VF103 User Manual の第 5、9、11 章](https://www.gd32mcu.com/data/documents/userManual/GD32VF103_User_Manual_Rev1.4.pdf)
と [データシートの ADC 特性（表 4-24、4-25）](https://www.gd32mcu.com/data/documents/datasheet/GD32VF103_Datasheet_Rev1.7.pdf#page=63)です。

`adc_bench` は直前の送信完了を待ち、512 組を測定してから最後の 1 組と集計結果を表示します。

| 表示 | 計測範囲 |
| --- | --- |
| `avg` / `min` | ソフトウェアトリガー直前から DMA 転送完了の検出までの平均・最短時間。ポーリングとタイマー読み取りを含む。1ch 換算は平均の 1/3 |
| `max` | 最短時間の逆数から求めた 3ch 組数/秒と、3 倍した全チャネル合計のサンプル数/秒 |
| `sustained` | 512 組の取得数を実経過時間で割った実効組数/秒。ループ処理、受信確認、結果の読み出しを含み、文字列整形と送信は除外 |
| `UART` | 整形済みの最終測定行を送信し始める直前から USART0 の送信完了フラグ TC まで。集計結果やプロンプトは除外 |

電流フィードバック FOC では [Scan](src/lib.rs) の `raw` を電流換算に利用できます。
各相に約 3.04 µs ずつの取得時刻差があります。PWM 同期が必要な場合はソフトウェアトリガーを
タイマーイベントに切り替え、DMA 完了時の制御処理と低頻度の UART 表示を分離してください。
このテストでは PWM 駆動、電流センサーのゼロ点補正、FOC 演算は行いません。
