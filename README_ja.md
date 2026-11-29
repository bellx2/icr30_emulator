# IC-R30 エミュレーター

[English](README.md) | 日本語

IC-R30 のメイン CPU（Renesas RX64M、ビッグエンディアン）用ファームを実行するエミュレーターで、GDB 17.2 の RX 命令セットシミュレーター（sim/rx）を土台にし、RX64M の周辺の最小モデルを足しています。  
DSP（TI TMS320C5517）は C55x 命令セットシミュレーター（c55sim）で動かします。SDR（RTL-SDR など）を受信源として利用できます。  
このエミュレーターは nikachu2012 氏の [DJ-X100 エミュレーター](https://github.com/nikachu2012/djx100_emulator) の IC-R30 版にあたり、C55x シミュレーターと全体の設計を引き継いでいます。

<img src="docs/screenshot.png" alt="操作 UI の画面（LCD、キー、CI-V、受信源、入力スペクトル）" width="720">

バージョンは `VERSION` にあり、変更履歴は [CHANGELOG.md](CHANGELOG.md) にあります（英語）。

このリポジトリはエミュレーターだけを含み、IC-R30 のファーム（実行できる形の CPU と DSP のイメージ）は含みません。

## 構成

| パス | 内容 |
|---|---|
| `src/*.c` | CPU 側: 起動と実行ループ（`rxemu.c`）、周辺のモデル（I/O の振り分け、タイマーと ICU、SCI、EEPROM、キー、音声バス、CI-V、GPS） |
| `src/c55/` | C55x シミュレーター（`c55sim`）と DSP ボードのモデル（`r30dsp`） |
| `src/sdr.cpp` | SDR の IQ（IQ 録音 WAV / rtl_tcp / RTL-SDR）を DSP の IF 入力に変換します。レベル測定とアナログ FM/AM の復調も行います |
| `src/gui.py` | 操作 UI（tkinter）。LCD 表示、キー、受信モード、受信源、音声再生・録音 |
| `src/rf_test.py` | 受信系の自動試験 |
| `src/mk*.py`、`src/siggen.py`、`src/lcd.py`、`src/rxdis.py` | 道具: 試験信号と EEPROM の作成、DSP の逆アセンブルリストの作成（`mkcoff.py`）、LCD の PNG 化、CPU の逆アセンブル |
| `src/patches/` | sim/rx の `mem.c` `rx.c` `reg.c` へのパッチ |
| `third_party/` | 同梱の音声デコーダ（mbelib、ambe2-c） |

ファイルごとの役割は [docs/internals_ja.md](docs/internals_ja.md#ソースの構成) にあります。

## 必要なもの

- macOS（Apple シリコン）。動作確認をした環境です
- C / C++17 コンパイラ、`make`、`patch`（Apple clang 21 で確認）
- GDB 17.2 のソース（下のビルド手順で取得します。使うのは RX シミュレーターだけです）
- Python 3（3.12 で確認）と [uv](https://docs.astral.sh/uv/)。この README のコマンドは必要なパッケージ（numpy、scipy、pillow、sounddevice）を uv で取得します
- TI の **C5500 code generation tools**（TI が無償で配布しています。場所は `C5500_CGT` で指定、既定 `~/tools/ti-cgt-c5500`）。DSP シミュレーターが TI の逆アセンブラのリストから命令を解読するので、このツールは DSP ファームの実行用の逆アセンブルに 1 度だけ使います
- ファームのイメージ（下の「入力イメージ」）
- 任意: RTL-SDR ドングルと librtlsdr（`brew install librtlsdr`）、または rtl_tcp サーバー

## ビルド

GDB のソースを取得し、rx-elf 向けに sim だけをビルドしてから、このディレクトリで make します。

```sh
curl -LO https://ftp.gnu.org/gnu/gdb/gdb-17.2.tar.xz && tar xf gdb-17.2.tar.xz
mkdir build && cd build
../gdb-17.2/configure --target=rx-elf --disable-gdb --disable-gdbserver --disable-gprofng \
  --disable-nls --disable-werror --disable-readline --without-zstd
make -j8 all-sim
cd /path/to/icr30_emulator
make GDB_SRC=/path/to/gdb-17.2 GDB_BUILD=/path/to/build
```

## 入力イメージ

次のファイルを `run/` に置きます。ファームのイメージ（上の 2 つ）はこのリポジトリに含みません。

| ファイル | 中身 |
|---|---|
| `run/r113.bin` | CPU のイメージ（2 MiB。コードフラッシュ上位 0xFFE00000〜0xFFFFFFFF にそのまま置く形、ビッグエンディアン）。既定はファーム 1.13 で、Icom 公式のファームの更新ファイル `R30E113.dat` の CPU 用の領域から抽出したもの |
| `run/dsp/R30E113_dsp.bin` | DSP（C5517）のブートイメージ。同じ `R30E113.dat` の DSP 用の領域から抽出したもの（ファーム 1.13 の DSP のバージョンは 1.03） |
| `run/dsp/R30E113_dsp_r.dis` | DSP イメージの逆アセンブルリスト（c55sim が命令の解読に使います）。`python3 src/mkcoff.py run/dsp/R30E113_dsp.bin run/dsp` で作ります（「必要なもの」の TI のツールを使います） |
| `run/sd.img`（任意） | microSD カードのイメージ（MBR と FAT32）。あれば挿した状態で起動します。作り方は[使い方](docs/usage_ja.md)にあります |
| `run/ee_normal.bin` など | EEPROM（256KB）。`python3 src/mkee.py run/r113.bin run/ee_normal.bin` で、通常モードで起動するマーカー入りのものを作れます |

`R30E113.dat` は、Icom が公式サイトで配布している IC-R30 のファームの更新ファイル（Ver.1.13）です。CPU 用と DSP 用の領域は実行できる形では入っていないので、抽出して実行できる形に戻してから使います。その方法はこのリポジトリでは扱いません。

## すぐ試す

操作 UI を起動します。

```sh
uv run --with pillow --with numpy --with sounddevice python src/gui.py                 # 無信号
uv run --with pillow --with numpy --with sounddevice python src/gui.py --sdr usb       # RTL-SDR
```

コマンドラインから実行します。

```sh
./rxemu -n 2000000000 -l run/io.log -E run/ee.bin run/r113.bin
```

受信系の自動試験を実行します（約 25 秒）。

```sh
uv run --with numpy python src/rf_test.py
```

## ドキュメント

- [docs/usage_ja.md](docs/usage_ja.md): 操作 UI、rxemu のオプションと環境変数、CI-V、試験信号
- [docs/internals_ja.md](docs/internals_ja.md): ソースの構成、メモリマップ、無線機のモデル、c55sim への変更、制限事項

## 謝辞

このプロジェクトは nikachu2012 氏の [DJ-X100 エミュレーター](https://github.com/nikachu2012/djx100_emulator) をもとに作ったもので、基礎の多くをそこから引き継いでいます。作者に深く感謝します。

- C55x シミュレーター（`src/c55/c55sim.*`）、信号の生成（`src/siggen.py`）、DSP の逆アセンブルリストの作成（`src/mkcoff.py`、`src/bootimg.py`）、同梱の ambe2-c（`third_party/ambe2-c`）は、DJ-X100 エミュレーターから取り込みました。mbelib による D-STAR の復号（`third_party/mbelib`）は、そのフォークから取り込みました。
- 全体の設計も DJ-X100 エミュレーターの考え方に従っています（受信部のレベルモデル、ファームの処理の層で受け渡す PC リンク、高速経路、DSP の別スレッド実行と待ちループの畳み込み）。

GNU binutils-gdb（RX シミュレーター `sim/rx`）、[mbelib](https://github.com/szechyjs/mbelib)、[DSD](https://github.com/szechyjs/dsd)、ambe2-c も利用しています。

## ライセンス

| 部分 | 出どころ | ライセンス |
|---|---|---|
| 全体（下の取り込み分を除く） | このプロジェクト | GPL-3.0-or-later（`LICENSE`） |
| `src/patches/`（sim/rx への変更）と、ビルド時に取り込む GDB の sim/rx | GNU binutils-gdb、Free Software Foundation | GPL-3.0-or-later |
| `src/c55/c55sim.*`、`src/siggen.py`、`src/mkcoff.py`、`src/bootimg.py` | DJ-X100 エミュレーター（djx100_emulator）から写したもの。`c55sim` は変更あり | GPL-3.0-or-later |
| `third_party/mbelib` | mbelib（D-STAR の 3600x2400 のみ。`third_party/mbelib/VENDORED.md`） | ISC |
| `third_party/ambe2-c` | ambe2-c（`third_party/ambe2-c/VENDORED.md`） | MIT |

## 免責事項

Icom、IC-R30、D-STAR は各社の商標または登録商標です。このプロジェクトは Icom とは関係がなく、承認も受けていません。Icom のファームやその他の著作物は配布していません。電波法は、自分宛てでない通信の内容を漏らしたり窃用したりすることを禁じています。
