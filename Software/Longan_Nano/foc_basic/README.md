# Longan Nano 三相 PWM・電圧モード FOC

GD32VF103CBT6 用の Rust `no_std` ファームウェアです。PSC-OS の
`os_rust_rv64/src/rv64/shell.rs`、`board/sg2002/pwm.rs`、`board/sg2002/foc.rs` を基に、
[Longan Nano のシェル](../shell/)、[I2C 転送処理](../i2c_test/src/i2c.rs)、[エンコーダー読み出し](../i2c_test/src/encoder.rs)を利用します。
I2C とエンコーダーのソースを直接参照するので、隣の `i2c_test` ディレクトリを残してください。外部 crate は不要です。

**起動時、pwm_init 後、停止時は EN と三相出力を Low にします。**
リセット中や DFU 中にもドライバーが無効になるよう、EN は外部でプルダウンしてください。
本プログラムは 3PWM 入力と正論理 EN を持つ外部ドライバー用です。相補 PWM、デッドタイム生成、
相電流計測、過電流・過熱保護、速度制限は実装していません。モーターの電源を独立して遮断できるようにし、
外部の電流制限・保護を使ってください。UART ケーブルを抜いても停止しません。

## 配線

電源を切り、[基板回路図](../../../Docs/Images/sipeed_longan_nano_schematic.png)と
[ピン配置図](../../../Docs/Images/Longan-nano_PINOUT.svg)で端子を確認してください。

| 用途 | 端子 | ヘッダー | 接続先 |
| --- | --- | --- | --- |
| TIMER3 CH0 / CH1 / CH2 | PB6 / PB7 / PB8 | P4-13 / 14 / 15 | ドライバーの U / V / W 入力 |
| EN | PB9 | P4-16 | High で有効になるドライバーの EN |
| I2C1 SCL / SDA | PB10 / PB11 | P3-3 / 2 | AS5600 SCL / SDA |
| USART0 TX / RX | PA9 / PA10 | P2-2 / 3 | 3.3 V USB-UART の RX / TX |
| GND | GND | P2-1、P4-17 / 18 | ドライバー、センサー、USB-UART の共通 GND |

**PB6・PB7 は PWM 出力です。** [i2c_test](../i2c_test/README.md) の I2C0 に接続した機器と
プルアップを外し、AS5600 を I2C1 に移してください。I2C1 は起動時に 400 kHz に設定します。
SCL と SDA はそれぞれ 3.3 V にプルアップし、AS5600 の DIR は固定します。
センサーの配線は、このファームウェアのまま次の I2C 診断で確認できます。

## ビルドと接続

[既存シェルの開発環境](../shell/README.md)で以下を実行します。

```sh
cd Software/Longan_Nano/foc_basic
rustup target add riscv32imac-unknown-none-elf
make
make size
make test
```

`make` は `firmware.bin` と `target/riscv32imac-unknown-none-elf/release/foc_basic` を生成します。
`make test` はホストで模擬 UART・I2C・タイマーと三相波形を検証します。
書き込む場合はモーター電源を切り、BOOT を押しながら RESET を押して離し、BOOT を離します。
`sudo dfu-util -d 28e9:0189 -l` で対象を確認してから `make flash` で既存ファームウェアを上書きします。
通常起動後は USART0 を 115200 bps、8N1、フロー制御なしで開き、Enter で `PSC-MCU>` を表示します。

```sh
picocom -b 115200 -d 8 -y n -p 1 -f n /dev/ttyUSB0
```

## I2C 診断とエンコーダー読み出し

起動直後から **`pwm_init` なしで** 次の 5 コマンドを使用できます。モーター電源を切ったまま、
AS5600 に給電して試してください。バス番号は `1`（I2C1、PB10/PB11）専用です。
各コマンドは 1 行ずつ入力します。連続出力中はプロンプトと入力エコーが消えますが、
`encoder_stop` と入力して Enter を押すか、Ctrl+C で停止できます。

```text
i2c_scan 1
i2c_read 1 0x36 0x0B 3
encoder_read 1 as5600
encoder_stream 1 as5600 100
encoder_stop
```

| コマンド | 動作 |
| --- | --- |
| `i2c_scan 1` | 0x06 と 0x08～0x77 の書き込みアドレスに応答した機器を表示。AS5600 は 0x36 |
| `i2c_read 1 <addr> <reg> <len>` | 7 bit アドレスと 8 bit レジスタを 10 進または `0x` 付き 16 進で指定。1～32 バイトを受信順に 16 進表示 |
| `encoder_read 1 <type>` | 生値と角度を 0.001 度単位で 1 回表示 |
| `encoder_stream 1 <type> <Hz>` | 1～200 Hz の整数で連続表示。通信エラー時は自動停止 |
| `encoder_stop` | 連続表示を止め、UART の送信待ちや通信遅延で飛ばした周期数を `dropped` に表示 |

`type` は `as5600`（12 bit RAW ANGLE）または `mt6701`（14 bit、アドレス 0x06）です。
例えば上の 3 バイト読み出しで `I2C1: 20 08 00` と出た場合、STATUS は 0x20、角度は
0x800（2048、180 度）です。`encoder_read` と `encoder_stream` は磁石の状態を判定しません。
AS5600 の状態は上の `i2c_read` で確認してください。FOC 制御で使うセンサーは AS5600 に固定です。

駆動・位置合わせ中は診断を開始できません。`foc_stop` で停止し、進行中の転送が終わってから実行します。
診断中は駆動開始を受け付けません。連続表示を停止してプロンプトが戻ってから次の操作を行います。
診断結果は `foc_info` の角度や I2C 統計には反映されません。

## PWM・FOC コマンド

引数は 10 進整数です。`help` で一覧を表示します。設定変更とモード切り替えは停止中に行います。
運転中も `pwm_info`、`foc_info`、`foc_stop`、Ctrl+C が使えます。

| コマンド | 動作 |
| --- | --- |
| `pwm_init [pole_pairs]` | 極対数 1～32、既定 7。TIMER3 を 20 kHz に設定し、校正を無効化 |
| `pwm_info` | 端子、出力状態、極対数、指令回転数、回転磁界の角度・周波数、振幅、三相比較値 |
| `foc_start <rpm> [amplitude_percent]` | センサー不要の開ループ駆動。1～300 rpm、rpm × 極対数 ≤ 3000。振幅は 0～50%、既定 2% |
| `foc_amp <amplitude_percent>` | 開ループ中に振幅を 0～50% の指定値へ 250 ms かけて変更 |
| `foc_stop` | 駆動や位置合わせを中止して EN と PWM を無効化。Ctrl+C は改行不要 |
| `foc_align [percent]` | AS5600 を読みながら電気角を校正。振幅はバス電圧の 1～20%、**省略時 20%**。完了後に自動停止 |
| `foc_torque <percent>` | 校正後に −100～100% の q 軸電圧を指令。駆動中も変更可能 |
| `foc_info` | 直近の生角度、電気角、校正結果、指令、制御周期、I2C 統計、異常原因 |
| `foc_dir <direction>` | センサー方向を −1 または 1 に設定。既定 1。変更時は再校正が必要 |
| `foc_offset <cdeg>` | 既知の電気角オフセットを 0～35999（0.01 度単位）で手動設定。校正済みとして扱う |
| `foc_rate <Hz>` | 位置合わせ・トルク制御の更新周波数 100～1000 Hz、既定 1000 Hz |
| `foc_limit <percent>` | トルク指令 ±100% に対応する電圧振幅。バス電圧の 1～50%、既定 2%。開ループ・位置合わせには適用しない |

`foc_torque 0` は停止中なら出力を開始しません。トルク運転中は全相 50% のまま角度の取得を続けます。
`foc_amp 0` でも EN は有効です。**出力を切るには foc_stop または Ctrl+C を使用します。**
`foc_torque` は電圧指令で、実トルクや電流を保証しません。設定と校正結果は RAM 上だけに保持します。

## 確認手順

1. ドライバーを切り離して `pwm_init 7`、`pwm_info` を実行し、EN と三相が Low であることを確認します。
   `foc_start 20 2`、`foc_amp 3`、`pwm_info`、`foc_stop` を順に試し、オシロスコープで
   20 kHz の搬送波と停止時の Low を確認します。開ループは最初の 1 秒で振幅を上げ、その後 50 rpm/s で加速します。
2. ドライバーとセンサーを外した状態で `foc_align 1` を試し、EN が上がらずエラーになることを確認します。
   電源を切ってセンサーを接続し、ドライバーを外したまま再起動して `pwm_init 7`、`foc_align 1`、
   `foc_info` を試します。角度が静止したままなら読み出しに成功しても校正は失敗します。
3. 実際に回転させる場合はモーターを固定し、軸が自由に動ける状態で、極対数と電源・ドライバーの制限を確認します。
   以下は 7 極対の操作例です。各行の応答を確認し、`foc_align` の後は完了を待ちます。

```text
pwm_init 7
foc_dir 1
foc_rate 1000
foc_limit 2
foc_align 1
foc_info
```

`aligned=true` を確認した場合に限り、例えば `foc_torque 10` を短時間試し、`foc_stop` で停止します。
移動方向が逆なら相順と DIR を確認し、必要に応じて `foc_dir -1` で再校正します。

## foc_align の I2C 読み出しと診断

[制御処理](src/foc.rs)は I2C1 で AS5600（7 bit アドレス 0x36）の 0x0B から 3 バイトを連続受信します。
最初の正常応答と磁石の状態（MD=1、ML=MH=0）を確認してから EN を上げます。
以後は位置合わせの加速中・保持中も、トルク運転中も、毎制御周期に同じ読み出しを行います。
別途 I2C 初期化コマンドを入力する必要はありません。

```text
START → 0x6C → ACK → 0x0B → ACK → Repeated START → 0x6D → ACK
      → STATUS → ACK → RAW ANGLE 上位 → ACK → RAW ANGLE 下位 → NACK → STOP
```

- `foc_info` の `i2c_reads` は今回の運転で完了した読み出し数、`status` は直近の STATUS、
  `raw` は直近の有効な 12 bit 角度です。`foc_info` 自体は新たな読み出しを行いません。
  `i2c_us` は転送時間、`cycle_us` は読み出し開始から PWM 更新までの時間、`i2c_errors` は累積通信エラー数です。
- 位置合わせは 20 rpm を目標に電気角 1 周で止め、0.5 秒保持します。`align_travel_counts` の目安は
  方向 × 4096 ÷ 極対数です。移動方向・距離、推定極対数、最後の 0.1 秒のばらつきが合わない場合は `Alignment` で停止します。
  成功時は `raw`、`offset_cdeg`、移動量、読み出し回数を表示します。
- 電気角は「方向 × 機械角 × 極対数 − オフセット」を 1 周に折り返します。`bp` は 100 で 1% です。
- `I2c(Nack)` はアドレスや配線、`Magnet` は磁石の位置と磁界強度、`Deadline` は通信の遅延や制御周期を確認します。
  通信異常、磁石異常、制御周期超過、UART 受信エラーなどでは出力を切り、校正を無効にします。
  ソフトウェアによる監視は CPU が動作している間に限られます。

端子とタイマーは [GD32VF103 User Manual 第 7・15 章](https://www.gd32mcu.com/data/documents/userManual/GD32VF103_User_Manual_Rev1.4.pdf#page=107)、
角度と磁石の状態は [AS5600 データシートのレジスタ表](https://www.mouser.com/pdfdocs/AMS_AS5600_Datasheet_EN.PDF#page=18)を参照してください。
