# Longan Nano UART シェル

Sipeed Longan Nano（GD32VF103CBT6）を PC のシリアル端末から操作します。
[`led_blink`](../led_blink/) と同じ起動処理、メモリ配置、108 MHz のクロック設定を使います。
ファームウェアは Rust の `no_std` で実装し、OS、ヒープ、外部 crate は使いません。
起動時は赤色 LED を消灯し、PWM 出力は無効のままです。

## 配線

USB-C は基板の電源と DFU 書き込みに使います。シェルには別途 **3.3 V ロジックの USB-UART 変換器**を使います。
電源を切った状態で、[ピン配置図](../../../Docs/Images/Longan-nano_PINOUT.svg)を確認して次の 3 本を接続してください。

| Longan Nano | USB-UART 変換器 |
| --- | --- |
| PA9（USART0 TX） | RXD |
| PA10（USART0 RX） | TXD |
| GND | GND |

USB-C から給電するため、変換器の VCC は接続しません。
5 V ロジックや RS-232 の信号を直接接続しないでください。

## ビルドとテスト

Ubuntu での手順です。Rust は rustup の stable を使用します。
導入していない場合は [led_blink の環境構築手順](../led_blink/README.md)を参照してください。

```sh
cd Software/Longan_Nano/shell
sudo apt install build-essential binutils-riscv64-unknown-elf dfu-util picocom
rustup target add riscv32imac-unknown-none-elf
make
make size
make test
```

- `make` は release 版の `target/riscv32imac-unknown-none-elf/release/shell`（ELF）と `firmware.bin` を生成します。
- `make size` は ELF のセクションサイズを表示します。スタック上のバッファはこの値に含まれません。
- `make test` は PC 上で模擬 UART を使ってシェルをテストします。実機は不要です。
- `make disasm` は逆アセンブル結果を `firmware.disasm` に出力します。`make clean` でビルド生成物を削除できます。

## USB DFU での書き込み

1. BOOT を押しながらデータ通信対応の USB ケーブルで基板を PC に接続し、BOOT を離します。すでに給電している場合は BOOT を押しながら RESET を押して離し、最後に BOOT を離します。
2. `sudo dfu-util -d 28e9:0189 -l` で対象基板と `alt=0` を確認します。
3. `shell/` で `make flash` を実行します。ビルド後、Flash の `0x08000000` から既存のファームウェアを上書きします。
4. 書き込み後に起動しない場合は BOOT を離した状態で RESET を押してください。

## シェルの操作

変換器のデバイス名を `ls /dev/serial/by-id/` などで確認し、以下の `/dev/ttyUSB0` を置き換えます。
端末設定は **115200 bps、8 データビット、パリティなし、1 ストップビット、フロー制御なし、ローカルエコーなし**です。

```sh
picocom -b 115200 -d 8 -y n -p 1 -f n /dev/ttyUSB0
```

起動後に接続した場合は Enter を押して `PSC-MCU>` を表示します。
入力は基板側がエコーバックします。Backspace（BS または DEL）で末尾の 1 文字を削除し、Enter（CR、LF、CRLF）で実行します。
picocom の終了は Ctrl+A に続けて Ctrl+X です。

| コマンド | 動作 |
| --- | --- |
| `help` | コマンド一覧と使い方を表示 |
| `info` | 基板名、MCU、CPU クロック、UART 設定を表示 |
| `led` | 赤色 LED（PC13、Active Low）の状態を表示 |
| `led on` / `led off` / `led toggle` | 点灯、消灯、反転して変更後の状態を表示 |
| `uptime` | 起動時のクロック設定完了からの経過秒数を表示 |
| `reboot` | 応答を最後まで送信後、ウィンドウウォッチドッグで MCU をリセット |

```text
PSC-MCU> led on
led: on
PSC-MCU> led toggle
led: off
PSC-MCU> uptime
uptime: 12 s
PSC-MCU> reboot
rebooting...
PSC-MCU>
```

入力は 1 行 96 バイトまでの印字可能な ASCII とタブです。空白とタブで区切り、コマンド名の後に最大 8 引数を指定できます。
行長超過や受信エラーが起きると、その行を実行せずに改行まで破棄します。エラーが表示されたら次のプロンプトで入力し直してください。

## 制御処理との併用とコマンド追加

- [src/lib.rs](src/lib.rs) の `Shell::poll` は 1 回に受信、入力処理、送信を各最大 1 バイト進めます。送信できないときも呼び出し元に戻り、次回に再試行します。送信中の入力は 128 バイトのリングバッファに保存します。応答領域は改行とプロンプトを含め 512 バイトです。
- 115200 bps、8N1 では約 87 µs ごとに 1 バイト届きます。連続受信する場合は十分な余裕をもってこの間隔より短い周期で `poll` を呼び出してください。制御処理で間隔が延びる場合は UART の割り込みや DMA の利用を検討してください。現在の [src/start.S](src/start.S) は割り込みを無効にしています。
- [src/board.rs](src/board.rs) は USART0、LED、リセットを扱います。`uptime` は CPU クロックの 1/4 で動作する 64 ビットのシステムタイマーを使い、汎用タイマーは使用しません。
- ADC、PWM、I2C、FOC を追加する際は [src/commands.rs](src/commands.rs) の `led` を参考に、引数を受け取る関数、`run` の分岐、`HELP` の説明を追加します。必要な操作を `Board` と実機・テスト用の各実装に追加します。時間がかかる処理は制御側に依頼し、コマンド内では完了を待たずに戻ります。

レジスタ設定の参照先は [GD32VF103 User Manual の RCU、GPIO、WWDGT、USART 各章](https://www.gd32mcu.com/data/documents/userManual/GD32VF103_User_Manual_Rev1.4.pdf)、
[システムタイマーの定義](https://github.com/Nuclei-Software/nuclei-sdk/blob/master/SoC/gd32vf103/Common/Include/gd32vf103.h)、
[既存の USART0 使用例](../examples/gd32v_lcd/src/main.c)です。
