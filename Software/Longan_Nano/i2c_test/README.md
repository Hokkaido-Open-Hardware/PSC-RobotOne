# Longan Nano 2ch I2C テスト

GD32VF103CBT6（RV32IMAC、108 MHz）の I2C0 と I2C1 で磁気角度センサーを読み、
単独・逐次・並行の所要時間を比較します。[shell](../shell/) と [adc_test](../adc_test/) を基にした
独立した Rust `no_std` プロジェクトです。外部 crate、OS、ヒープは不要です。
起動時は赤色 LED を消灯し、PWM は一切有効にしません。

## ピン配置と配線

電源を切ってから、基板のシルク印刷と[ピン配置図](../../../Docs/Images/Longan-nano_PINOUT.svg)を照合して配線します。
[GD32VF103 データシートの LQFP48 ピン機能表](https://download.gigadevice.com/Datasheet/GD32VF103_Datasheet_Rev2.3.pdf#page=32)
と [Longan Nano 回路図の U2、P2、P3、P4](https://doc.nucleisys.com/nuclei_sdk/_images/sipeed_longan_nano_schematic.png) に基づき、
リマップ不要の組み合わせを選んでいます。

| 信号 | MCU 端子 | 回路図 | 接続先の例 |
| --- | --- | --- | --- |
| I2C0 SCL | PB6 | P4-13 | AS5600 SCL |
| I2C0 SDA | PB7 | P4-14 | AS5600 SDA |
| I2C1 SCL | PB10 | P3-3 | MT6701 B / SCL |
| I2C1 SDA | PB11 | P3-2 | MT6701 A / SDA |
| USART0 TX | PA9 | P2-2 | USB-UART の RXD |
| USART0 RX | PA10 | P2-3 | USB-UART の TXD |
| 電源 | 3V3 | P4-2 | 両センサーの 3.3 V 電源 |
| 共通 GND | GND | P2-1、P4-17/18 | 両センサーと USB-UART の GND |

- USB-C で給電します。USB-UART は **3.3 V ロジック**を使い、VCC は接続しません。USB-C は DFU にも使います。
- **SCL と SDA を各バスで独立に 3.3 V へプルアップ**します。短い配線では各 4.7 kΩ を出発点とし、
  400 kHz では配線容量、立ち上がり時間、各デバイスの許容シンク電流に合わせて 2.2 kΩ などを検討します。
  モジュール上の抵抗との並列合成に注意し、5 V にプルアップされる基板は直結しないでください。
  MT6701 Rev.1.8 の表では立ち上がり・立ち下がりともに最大 150 ns です。波形でも確認してください。
- AS5600 単体の 3.3 V 動作では VDD5V と VDD3V3 をつないで 3.3 V を供給し、DIR を GND または VDD に固定します。
  MT6701（SOP-8）の場合は図17に従い MODE と 8 番端子を VDD に接続します。モジュールでは電源仕様と I2C モードのジャンパを確認します。
  いずれも電源直近にデータシート指定のデカップリングコンデンサを置きます。
- センサーの種類は入れ替え可能です。AS5600 を各バスに1個ずつ接続する場合も、バス間で SCL と SDA を結線しないでください。
  同一バス内では同じアドレスの機器を選別できません。
- LCD（PA5、PA7、PB0～PB2）、ADC 用 PA0、PA3、PA4、赤色 LED（PC13）、microSD（PB12～PB15）とは競合しません。
  PB6/PB7 への USART0 リマップ、PB10/PB11 の USART2、同じ端子のタイマー出力は併用できません。

## ビルド・DFU 書き込み

Ubuntu、rustup の stable と [adc_test の開発環境](../adc_test/README.md)を想定しています。

```sh
cd Software/Longan_Nano/i2c_test
sudo apt install build-essential binutils-riscv64-unknown-elf dfu-util picocom
rustup target add riscv32imac-unknown-none-elf
make
make size
make test
make disasm
```

`make` で `target/riscv32imac-unknown-none-elf/release/i2c_test`（ELF）と `firmware.bin` を生成します。
`make test` は模擬レジスタ、タイマー、UART を使ったホストテストです。
`make disasm` は `firmware.disasm` を生成し、`make clean` は生成物を削除します。

1. BOOT を押したまま RESET を押して離し、BOOT を離します。
2. `sudo dfu-util -d 28e9:0189 -l` で対象基板と `alt=0` を確認します。
3. `make flash` で Flash の `0x08000000` から既存ファームウェアを上書きします。必要なら BOOT を離した状態で RESET を押します。
4. USB-UART のデバイス名に合わせて端末を開きます。115200 bps、8N1、フロー制御なし、ローカルエコーなしで、Enter を押すと `PSC-MCU>` が出ます。

```sh
picocom -b 115200 -d 8 -y n -p 1 -f n /dev/ttyUSB0
```

### メモリ使用量

Rust 1.97.1 の release ビルドで確認した値です。ツールチェーンや最適化によって変わります。

| 項目 | 使用量 | 確認方法 |
| --- | ---: | --- |
| Flash | 25,368 B / 128 KiB（約 19.4%） | `make size` の text + data、`wc -c firmware.bin` |
| 静的 RAM | 0 B / 32 KiB | data 0 B、bss 0 B |
| スタック | 初期化中に少なくとも 2,448 B | 逆アセンブルの main 1,664 B と呼び出し先 Shell::new 784 B の合計 |

シェルの固定長バッファ、測定状態、センサーデータはスタック上にあります。
[memory.x](memory.x) で静的領域の後ろに最低 4 KiB の空きを要求します。実行中の最大スタック使用量は未測定です。

## 操作

`bus` は 0 または 1、`type` は `as5600` または `mt6701` です。アドレスとレジスタは10進数または `0x` 付きの16進数で指定します。
アドレスは R/W ビットを含まない7ビット、レジスタ番号は8ビット、長さは 1～32 バイトです。

| コマンド例 | 動作 |
| --- | --- |
| `help`、`info` | コマンド一覧、MCU・UART・両バスの設定 |
| `led`、`led on`、`led off`、`led toggle` | PC13 の赤色 LED の状態表示・操作 |
| `uptime`、`reboot` | 起動後の秒数表示、送信完了後の MCU リセット |
| `i2c_scan 0`、`i2c_scan 1` | 書き込みアドレスへの ACK を検索。通常の 0x08～0x77 に MT6701 の 0x06 を追加 |
| `i2c_status 0`、`i2c_status 1` | SCL・SDA、BUSY、GPIO 設定、I2C レジスタ、復旧前の記録を表示 |
| `i2c_speed 0 400` | I2C0 のみ 400 kHz に設定。100 または 400 を指定。起動時は両方 100 kHz |
| `i2c_read 0 0x36 0x0E 2` | AS5600 の ANGLE を2バイト読み、受信順に16進表示 |
| `encoder_read 0 as5600`、`encoder_read 1 mt6701` | 生値と角度を1回表示 |
| `encoder_stream 0 as5600 100` | 100 Hz で連続出力。1～200 Hz の整数、同時に1系列 |
| `encoder_stop` | 連続出力を停止し、過ぎた周期数を dropped として表示 |
| `i2c_bench 0 0x36 0x0C 2` | 指定バスでレジスタ読み出しを1024回計測 |
| `i2c_bench_dual` | 両バスのセンサーをアドレスから推定し、4条件を各1024回計測 |

連続出力中は入力エコーが止まります。`encoder_stop` を入力して Enter を押すと通常のシェルに戻ります。
先に停止してから他のコマンドを実行してください。27 MHz タイマーで予定時刻を管理し、
UART 送信や通信遅延で過ぎた周期は飛ばします。通信異常では自動停止します。

### スキャン成功後の timeout と Bus Busy の切り分け

まず 100 kHz で試します。以下は I2C0 に AS5600 をつないだ場合です。
`i2c_scan` が確認するのは書き込みアドレスへの応答までです。レジスタ送信や読み出しの成否は次の手順で確認します。

```text
PSC-MCU> i2c_status 0
PSC-MCU> i2c_status 1
PSC-MCU> i2c_scan 0
PSC-MCU> i2c_read 0 0x36 0x0B 1
PSC-MCU> i2c_read 0 0x36 0x0E 2
PSC-MCU> i2c_read 0 0x36 0x0B 3
PSC-MCU> i2c_bench 0 0x36 0x0C 2
PSC-MCU> i2c_status 0
PSC-MCU> i2c_scan 1
PSC-MCU> i2c_status 1
```

`i2c_status` の先頭は現在の値、`last fault` はそのバスで最後に復旧または再初期化が必要になった時点の値です。
この記録は復旧や次の成功後も残り、通常の NACK では更新しません。リセットで消えます。
診断では受信バッファ DATA を読みません。端子の論理値は一時点のサンプルで、抵抗値や波形は測れません。

- **アイドル時の目安** は `SCL=1 SDA=1 BUSY=0`、GPIO 設定は AF オープンドレインの `0xFF` です。
  PB6/PB7 は GPIOB_CTL0[31:24]、PB10/PB11 は GPIOB_CTL1[15:8] です。
  APB1 54 MHz で CTL1=0x0036、100 kHz は CKCFG=0x010E、RT=0x0037、400 kHz は CKCFG=0x802D、RT=0x0011 です。
- **SCL または SDA が Low** の場合、I2C1 では PB10 と PB11 の両方に 3.3 V への独立した外付けプルアップがあるか、
  センサーの電源、共通 GND、短絡を確認します。I2C0 側の抵抗は I2C1 には効きません。無配線・無抵抗のときは入力が不定です。
- **両方 High かつ BUSY=1 が続く** 場合、他のマスターがいないことを確認します。
  `i2c_speed 1 100` で I2C1 だけをリセットして再設定し、再度 `i2c_status 1` を実行します。
  転送途中の異常を記録した `last fault` では BUSY=1 になることがあります。

| エラーの wait 表示 | 待機していたイベント |
| --- | --- |
| `idle.I2CBSY=0`、`idle.SCL/SDA=1` | 開始前の BUSY 解除、両端子の解放 |
| `START.SBSEND`、`addrW.ADDSEND` | START 送出、書き込みアドレスの完了 |
| `reg.TBE`、`reg.BTC` | 送信バッファ空き、レジスタ番号の送信完了 |
| `restart.SBSEND`、`addrR.ADDSEND` | Repeated START 送出、読み出しアドレスの完了 |
| `rx.RBNE`、`last3.BTC`、`last2.BTC` | 受信データ到着、残り3バイト・2バイト時の転送完了 |
| `stop.STOP=0`、`stop.I2CBSY=0` | STOP 要求ビットのクリア、バス解放 |

再発時は `wait`、`rx`（DATA を読んだ数 / 要求数）、CTL0、STAT0、STAT1、SCL、SDA、BUSY を記録してください。
ロジックアナライザでは 0x0E の2バイト読み出しで、START → 0x6C → 0x0E → Repeated START → 0x6D →
上位バイト → ACK → 下位バイト → NACK → STOP の順を確認します。0x6C、0x6D は R/W 込みの値です。

### 角度データ

| センサー | 7 bit | 読み出し順 | 生値 |
| --- | --- | --- | --- |
| [AS5600 データシート p.18–19](https://www.mouser.com/datasheet/2/588/AS5600_DS000365_5-00-1877365.pdf#page=18) | 0x36 | 0x0C、0x0D を連続受信 | `((H & 0x0F) << 8) \| L`、0～4095 |
| [MT6701 Rev.1.8 §7.7 図20](https://www.magntek.com.cn/upload/pdf/202407/MT6701_Rev.1.8.pdf#page=22) | 0x06 | 0x03、0x04 をこの順で1バイトずつ別々に受信 | `(H << 6) \| (L >> 2)`、0～16383 |

AS5600 は SG2002 版の `read_angle()` と同じ未補正の RAW ANGLE を使用します。
設定反映後の ANGLE（0x0E、0x0F）とは値が異なることがあります。
MT6701 は工場出荷時のアドレスを前提とします。0x46 に書き換えた個体は汎用の `i2c_read` で確認してください。
角度は `raw × 360 / 2^分解能` を 0.001 度単位に丸め、0 度以上 360 度未満で表示します。
磁石の有無や磁界強度の判定は行いません。

## ベンチマーク

次は I2C0 に AS5600、I2C1 に MT6701 を接続した場合の手順です。各コマンドの終了を待ってから次を入力します。

```text
PSC-MCU> i2c_speed 0 100
PSC-MCU> i2c_speed 1 100
PSC-MCU> i2c_bench 0 0x36 0x0C 2
PSC-MCU> i2c_bench 1 0x06 0x03 1
PSC-MCU> i2c_bench_dual
PSC-MCU> i2c_speed 0 400
PSC-MCU> i2c_speed 1 400
PSC-MCU> i2c_bench 0 0x36 0x0C 2
PSC-MCU> i2c_bench 1 0x06 0x03 1
PSC-MCU> i2c_bench_dual as5600 mt6701
```

- `i2c_bench` は1回のレジスタ取引を測ります。上の MT6701 の例は上位バイトのみです。
  角度全体の取得時間は `i2c_bench_dual` の I2C1 行で確認できます。
- 引数なしでは各バスで 0x36、次に 0x06 の順に応答を調べます。機種 ID は確認しません。
  両方が応答する場合や同じセンサーを2台使う場合には、`i2c_bench_dual as5600 as5600` のように
  I2C0、I2C1 の順に機種を明示できます。
- I2C0 単独、I2C1 単独、I2C0 完了後に I2C1 を開始する sequential、両方を同じループで開始する parallel の順で測ります。
  並行時はハードウェア I2C の転送が重なります。CPU は両バスを交互にポーリングするため、開始時刻は完全には一致しません。
  割り込みと DMA は使いません。
- 直前の USART0 送信完了（TC）と自動判別を待ち、各回の読み出し準備から最終 STOP・バス解放の確認までを
  `mcycle` 下位32ビットの差で計測します。ポーリング、UART 受信確認、タイマー参照などのソフトウェア処理と通信待ちを含む経過クロックです。
  UART 送信、結果の整形、各回の集計は計測外です。通信エラーでは計測を打ち切り、不完全な統計は出しません。
- `avg/min/max` は平均・最短・最長の順で、`cycles` と `us` を表示します。`max=... Hz` は
  `108000000 / 最短クロック数` の整数部です。2系統の行では毎秒のペア数を表します。
  最短時間から求めた上限であり、持続可能な制御周波数やセンサー内部の更新レートは別途確認が必要です。

## ドライバと FOC への移植

[GD32VF103 User Manual 第17章](https://www.gd32mcu.com/data/documents/userManual/GD32VF103_User_Manual_Rev1.4.pdf#page=347)
のマスター受信手順 Solution B に従います。[ハードウェア設定](src/board/i2c.rs) は APB1 54 MHz に対し、
標準モードは CLKC=270、RT=55、Fast モードは Low:High=2:1、CLKC=45、RT=17 です。

- [i2c.rs](src/i2c.rs) の `Request::read` と `Transfer::poll` は、START、アドレス+W、レジスタ、Repeated START、
  アドレス+R、データ、最終 NACK、STOP を処理します。
  [GigaDevice 公式ドライバ V1.1.0](https://github.com/GigaDevice-Semiconductor/GD32VF103_Firmware_Library/blob/master/Firmware/GD32VF103_standard_peripheral/Source/gd32vf103_i2c.c)
  の `i2c_flag_clear` に合わせ、ADDSEND は STAT0 → STAT1 の連続読み出しでクリアします。
  送信時は TBE を待ってレジスタ番号を書き、BTC を待って STOP を挟まずに Repeated START を要求します。
  - 1バイトは ACK を無効にし、ADDSEND クリア直後に STOP を要求して RBNE で読みます。
  - 2バイトは Repeated START の前に POAP をセットし、ACK を無効にして ADDSEND をクリアします。BTC 後に STOP を要求して2回読みます。
  - 3バイト以上は残り3バイトまで RBNE ごとに読み、BTC で ACK を無効にして1回読みます。次の BTC で STOP を要求して2回読みます。
  - NACK は AERR をクリアして STOP を要求します。STOP と BUSY の解除後に POAP をクリアして ACK を再び有効にします。
- [encoder.rs](src/encoder.rs) の `Sensor::read(now)` が返す `EncoderRead` をバスごとに1つ保持します。
  タイマー下位32ビットを渡して `poll(port, now)` を繰り返し、`Ready(Ok(angle))` のときだけ `angle.raw` を採用します。
  各呼び出しは次のイベントを待たずに戻ります。同じバス上で転送を重ねず、完了まで同じポートを使用してください。
- 通常の NACK は STOP を発行します。バス使用中または線が Low のまま 2 ms 経過すると Bus Busy、
  転送中にイベントが 2 ms 進まないと timeout を返します。バスエラーと固着時は対象ポートだけ GPIO オープンドレインに切り替え、
  SDA 解放用に SCL を最大9回駆動し、STOP を試みて同じ速度で周辺回路を再初期化します。SCL 解放待ちにも期限を設けています。
  単一マスター専用です。短絡や電源異常が続く場合は配線を直してから再実行してください。
- SG2002 版は DW_apb_i2c の FIFO を使い、モーター読み取りの異常時に復旧を保留します。
  このテストでは `poll` 後の `fault()` から後始末の完了前に異常を検知でき、シェルには後始末後に通知します。
  FOC に組み込む場合は異常時にそのサンプルを無効にして駆動を停止し、復旧用の `poll` を制御周期外で継続してください。
  イベントごとのタイムアウトとは別に、制御側で角度の鮮度と1周期の期限を管理してください。

## 実機確認手順

1. モーター駆動を切り離し、プルアップのみで起動します。`info`、`led toggle`、`uptime`、`reboot` と再起動後の両バス 100 kHz を確認します。
2. センサーなしで `i2c_scan 0`、`encoder_read 1 mt6701` を実行し、未検出・NACK 後にプロンプトが戻ることを確認します。
3. 電源を切ってセンサーを配線し、両バスをスキャンします。磁石を回して生値と角度の追従、1回転での折り返しを確認します。
   同一アドレス2台でも片方だけ回したときに対応するバスの角度だけが変化することを確認します。
4. `encoder_stream 0 as5600 100` と `encoder_stop` で連続動作、停止、dropped を確認します。
5. 上のベンチマークを実行し、ロジックアナライザで両バスの周波数、Repeated START、最終 NACK、STOP、
   逐次時と並行時の SCL の重なり、測定中の UART TX 無通信を確認します。
6. オープンドレインの試験治具で一方の SDA を Low に保ち、Bus Busy、復旧クロック、他方のバスの動作を確認します。
   SDA 解放後に再度読み出せることを確認します。実機での転送時間と復旧動作は未検証です。
