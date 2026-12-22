# Longan Nano 赤色 LED 点滅テスト

Sipeed Longan Nano（GD32VF103CBT6、RV32IMAC）用のベアメタル Rust プログラムです。
起動後、基板上の赤色 LED（PC13）を 1 秒点灯、1 秒消灯の順に繰り返します。
1 周期は 2 秒です。OS、ヒープ、外部 crate は使いません。

## Ubuntu での環境構築

Ubuntu 26.04 で Rust stable 1.97.1、Cargo 1.97.1、dfu-util 0.11 を使用してビルド環境を確認しました。
以下のコマンドはリポジトリのルートから実行します。

```sh
cd Software/Longan_Nano/led_blink
sudo apt update
sudo apt install build-essential binutils-riscv64-unknown-elf dfu-util
```

rustup が未導入の場合は、Ubuntu のパッケージからインストールします。

```sh
sudo apt install rustup
rustup default stable
```

stable に RV32IMAC ターゲットを追加し、ツールのバージョンを確認します。
既定のツールチェーンが stable 以外の場合は、このシェルで `export RUSTUP_TOOLCHAIN=stable` を実行してください。

```sh
rustup target add --toolchain stable riscv32imac-unknown-none-elf
rustup target list --installed --toolchain stable
rustc --version
cargo --version
riscv64-unknown-elf-objcopy --version
dfu-util --version
```

## ビルドと確認

`led_blink/` で `make` を実行します。Cargo の release ビルド後、objcopy で BIN を生成します。

| コマンド | 動作 |
| --- | --- |
| `make` | ELF と書き込み用の `firmware.bin` を生成 |
| `make size` | text、data、bss のサイズをバイト単位で表示 |
| `make disasm` | 逆アセンブル結果を `firmware.disasm` に出力 |
| `make clean` | `target/`、`firmware.bin`、`firmware.disasm` を削除 |
| `make flash` | ビルド後、USB DFU で実機に書き込み |

```sh
make
make size
make disasm
ELF=target/riscv32imac-unknown-none-elf/release/led_blink
riscv64-unknown-elf-readelf -h -S -l "$ELF"
riscv64-unknown-elf-nm -n "$ELF"
```

ELF のエントリポイント `_start` と `.text` の先頭は `0x08000000` です。
`memory.x` で Flash 128 KiB、SRAM 32 KiB を定義しています。
`.data` と `.bss` は `0x20000000` から順に配置し、スタックは `0x20008000` から下向きに伸びます。
このプログラムの `.data` と `.bss` はいずれも 0 バイトです。`make size` の表示に実行時のスタック使用量は含まれません。

## USB DFU での書き込み

1. 基板の **BOOT ボタンを押しながら**、データ通信対応の USB ケーブルで PC に接続します。DFU モードに入ったら BOOT ボタンを離します。
2. `sudo dfu-util -d 28e9:0189 -l` で対象のデバイスと `alt=0` を確認します。
3. 実機の Flash を上書きするときに限り、`led_blink/` で `make flash` を実行します。
4. 書き込み後に起動しない場合は、BOOT を離した状態で RESET を押すか、USB を再接続します。
5. 赤色 LED が 1 秒点灯、1 秒消灯を繰り返すことを確認します。PC13 を測定する場合、点灯中は Low、消灯中は High です。

`make flash` がビルド後に実行するコマンドは以下のとおりです。

```sh
sudo dfu-util -d 28e9:0189 -a 0 -s 0x08000000:leave -D firmware.bin
```

## 起動処理とタイマー

- `src/start.S` で割り込みを禁止し、グローバルポインタ、スタック、例外時の停止先を設定します。`.data` を Flash から SRAM へコピーし、`.bss` をゼロ初期化して Rust の `main` に移ります。
- `src/board.rs` で外部水晶 8 MHz を 2 分周し、PLL で 27 倍にします。CPU、AHB、APB2 は 108 MHz、APB1 は 54 MHz です。水晶と PLL の安定を確認してから切り替えます。
- PC13 は Active Low です。出力ラッチを High にしてから汎用プッシュプル出力（2 MHz）に切り替えます。
- TIMER2 は APB1 の分周比が 2 のため、入力が 108 MHz になります。`PSC = 10799`、`CAR = 9999` なので、更新頻度は `108,000,000 / (10799 + 1) / (9999 + 1) = 1 Hz` です。分周値を反映するための初回ソフトウェア更新は、カウント開始前に処理します。
- `src/main.rs` で赤色 LED を点灯して TIMER2 を開始し、更新フラグ `UPIF` をポーリングして 1 秒ごとに反転します。待機中も CPU は動作します。PWM 出力は無効のままです。

GPIO は公式サンプルの [main.c](../examples/gd32v_lcd/src/main.c) と [LED 定義](../examples/gd32v_lcd/include/gd32v_pjt_include.h)、
TIMER2 は [tf_card.c の init_timer2](../examples/gd32v_lcd/src/fatfs/tf_card.c) を参考にしています。
レジスタ設定は [GigaDevice GD32VF103 User Manual](https://www.gd32mcu.com/data/documents/userManual/GD32VF103_User_Manual_Rev1.4.pdf) の RCU、GPIO、汎用タイマーの各章を参照してください。
