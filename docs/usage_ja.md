# 使い方

[English](usage.md) | 日本語

コマンドはリポジトリのルートで実行します。ビルドと入力イメージは [README](../README_ja.md) を参照してください。

## 操作 UI

```sh
uv run --with pillow --with numpy --with sounddevice python src/gui.py [--sdr 受信源] [--gain dB] [--sd イメージ]
```

受信源には IQ 録音（`run/test_1304800000Hz.wav`）、`tcp:host:port`（rtl_tcp）、`usb`（RTL-SDR）のどれかを指定します。指定しなければ無信号になります。

- キー: 実機と同じ配置で、マウスで押している間だけ押下になります。電源キーは起動時に操作 UI が自動で押します。
- 電源: PWR は電源キーです。短く押すとスピーチ、長く押すと電源が切れます（rxemu は EEPROM を保存して終了し、LCD が消えます）。電源が切れているときに PWR を押すと電源が入ります（エミュレーターを起動し直します）。
  キーボード: 0〜9 と . = テンキー、f = F-INP、m = MENU/ENTER、q = QUICK、d = MAIN/DUAL、v = VFO/MR、w / x = ▲ / ▼、a / e = ◀ / ▶、+ / - = VOL、l = SQL。
- ダイヤル: ◀◀ ◀ ▶ ▶▶ ボタン、LCD 上のマウスホイール、←/→ キーで回します。
- モード: MODE キーを押し、ダイヤルで選んで、もう一度 MODE キーを押します。「Mode」欄は系統0 の設定値を直接書き換えます。D-STAR は MODE キーで選ぶ必要があります。
- 周波数: 「Frequency」欄に MHz を入れて「Set」を押します。スペクトルをクリックしても同調します。
- 入力スペクトル: 系統0 のチャネル（チャネルフィルタの前 / 後）、そのウォーターフォール、受信源の帯域全体を表示します（1 秒に約 5 回更新）。`--no-spec` を付けると表示しません。
- CI-V: 16進のフレーム（例 `FEFE9CE003FD`）を入れて「Send」を押します。`--civ-port 7374` を付けると、tcp 127.0.0.1:7374 でも待ち受けます。
- 録音: 「Record」で音声を `run/rec_*.wav` に保存します。「IQ record」は生の IQ を `run/iq_<日時>_<中心Hz>Hz.wav` に保存します。このファイルは `--sdr` でそのまま再生できます。
- SD カード: `run/sd.img`（または `--sd イメージ`）があれば microSD カードとして挿します。設定、CSV、受信ログ、録音は実機と同じくここに保存されます。イメージはディスク全体（MBR と FAT32 のパーティション 1 つ、1 GB 以上）です。macOS では、`mkfile -n 2g run/sd.img`、`diskutil image attach --noMount run/sd.img`、`diskutil partitionDisk diskN MBR FAT32 R30 100%`、`diskutil eject diskN` の順で作れます。中身を見るときは、先に GUI を閉じてからイメージを接続します（`hdiutil attach -imagekey diskimage-class=CRawDiskImage run/sd.img`）。エミュレーターの実行中に Mac からも書き込むと、イメージが壊れます。
- ファームの更新: `--flash FILE` を付けるとコードフラッシュを FILE に保つので、本体の更新（SD カードに `.dat` を置いて MENU > SD カード > ファームウェアアップデート）がそこに書かれ、更新の最後のソフトウェアリセットのあと GUI がエミュレーターを起動し直します。イメージに戻すときは FILE を消すか、`--flash` なしで起動します。
- 状態: EEPROM には `run/ee_gui.bin` を使います（なければ作ります。`--eeprom FILE` で別のファイルを使います）。設定は次回の起動に引き継がれます。rxemu の標準エラーは `run/gui_stderr.log` に書き出します。
- `--scale N` で液晶の倍率を指定します。`--selftest 秒` を付けると、指定した秒数が経った時点の LCD を `run/gui_selftest.png` に保存して終了します。
- Tk が `Can't find a usable init.tcl` で失敗する場合は、`TCL_LIBRARY` / `TK_LIBRARY` に uv の Python の `lib/tcl8.6` / `lib/tk8.6` を指定します。

## rxemu

```sh
CPI=4 KEYS=0:pwr:3000 ./rxemu -n 2000000000 -l /dev/null -E run/ee_normal.bin \
  -S run/dsp/R30E113_dsp.bin -L run/dsp/R30E113_dsp_r.dis -R run/test_145000000Hz.wav run/r113.bin
```

| オプション | 内容 |
|---|---|
| `-n N` | 最大命令数（既定 5000万） |
| `-E FILE` | EEPROM。起動時に読み込み、終了時に保存します |
| `-S dsp.bin -L dsp.dis` | DSP を c55sim で動かします |
| `-R 受信源` | SDR の受信源: `xxx_<Hz>Hz.wav`（IQ 録音、繰り返し再生）、`tcp:host:port`（rtl_tcp）、`usb` / `usb:N`（RTL-SDR） |
| `-G dB` | チューナーゲイン（省略時はチューナー AGC） |
| `-C FILE` | SD カードのイメージ（ディスク全体、MBR と FAT32）。そのまま読み書きします。指定しなければカードなしです |
| `-F FILE` | コードフラッシュ（4 MB、0xFFC00000〜0xFFFFFFFF）を FILE に保ちます。起動時に FILE があれば読み込み（イメージの代わりになります）、終了時に保存するので、ファームの更新が次の起動に残ります。イメージに戻すときは FILE を消します |
| `-D FILE` | 停止時に内蔵 RAM を書き出します。`python3 src/lcd.py ram.bin lcd.png` で LCD の画像にできます |
| `-l FILE` | I/O レジスタの初回アクセスのログ（既定 `io.log`） |
| `-P FILE`、`-T N` | 初めて実行した PC を記録 / N 命令目からレジスタ変化をトレース |
| `-i` | 対話モード（操作 UI が使います。ファームが電源を切ると `POWER off`、ソフトウェアリセットで `POWER reset` を出し、どちらも実行を終えます）。標準入力に `key`、`enc`、`freq`、`civ`、`poke`、`lcd`、`audio`、`stat`、`spec`、`iqrec`、`quit` を送ると、標準出力に 1 行で返します |

環境変数は次のとおりです。

| 変数 | 内容 |
|---|---|
| `KEYS=t:キー:長さ,..` | 時刻 t ms にキーを押し、長さ ms 後に離します（k1a〜k9c、pwr、x1〜x3、g3、g6）。起動には `0:pwr:3000` が要ります |
| `ENC=t:クリック数,..` | 時刻 t ms にダイヤルを回します（負で逆転） |
| `CPI=n` | CPU の 1 命令あたりの ICLK サイクル数（既定 1。GUI は 4 を使います。`--cpi 6` にすると DCR の復号が実時間に追いつきますが、起動に時間がかかります） |
| `POKE=step:addr:val,..` | 指定の命令数で CPU の RAM に 1 バイト書きます（例: `POKE=540000000:15528:06` で系統0 を USB に） |
| `DSP_WAV=FILE` | 音声（48kHz）を WAV に書きます |
| `CIV_PORT=ポート` | CI-V を tcp 127.0.0.1 で待ち受けます |
| `SQL_SNR=dB` | AUTO スケルチが開く SNR（既定 5） |
| `GPS=0`、`GPS_POS=緯度,経度` | GPS を止めます / 位置を指定します |
| `DCR_EC=鍵` | DCR の秘話の鍵（既定は無線機に設定した値） |
| `REALTIME=0/1` | 実時間に合わせます（対話モードでは既定で有効） |

調査用の環境変数は次のとおりです。詳しくはソースのコメントを参照してください。

| 変数 | 内容 |
|---|---|
| `BREAK=addr[,回数[,rN=値]]` | その PC を通ったときに CPU の状態を表示 |
| `WATCH=lo-hi`、`RWATCH=lo-hi` | CPU の RAM の書込み / 読み出しを監視 |
| `IOTRACE=lo-hi`、`SAMPLE=FILE` | 範囲内の I/O アクセスをすべて記録 / 9973 命令ごとに PC を記録 |
| `PIDR=port:val,..`、`ADC=unit:ch:val,..` | ポート入力 / A/D 値 |
| `INJECT=t_ms:buf:size:widx:16進,..`、`USBCONN=1` | ファームの受信リングへバイト列を書きます / USB の状態を「接続済み」に保ちます |
| `COLDRESET=1`、`ENC_MS=ms` | 通常のリセットとして起動 / ダイヤルの 1 段にかける時間（既定 40） |
| `SCILOG=DIR`、`SCIRX=hh`、`TPUDBG=1` | SCI の送受信バイトを記録 / クロック同期 SCI が受信する値 / TPU1 のアクセスを表示 |
| `AFMUTE=0`、`AFBUSLOG=FILE` | 電子ボリュームを無視 / 電子ボリュームへ送ったバイト列を記録 |
| `DET_SCALE=x`、`DSP_GAIN=x` | DSP に入れる FM 検波出力の倍率（既定 14）/ DSP の音声の倍率（既定 4） |
| `AF_GAIN=x`、`SSI_GAIN=x` | 受信音の倍率（既定 4）/ 録音の再生とスピーチの倍率（既定 8） |
| `RX_NOFAST=1` | ネイティブの高速経路を無効にします |
| `SDLOG=1` | SD カードのコマンドと DMA 転送を表示します |
| `FACILOG=1` | コードフラッシュの消去・書き込みのコマンドを表示します |
| `DSP_THREAD=0`、`DSP_NOPOLL=1` | DSP を逐次実行 / 待ちループの畳み込みを無効にします |
| `DSP_VOCODER=1` | mbelib / ambe2-c に置き換えず、DSP 自身の音声合成を使います |
| `DSP_RXFILE=FILE`、`DSP_IFFILE=FILE` | I2S3 受信 / IF 入力をファイルから入れます |
| `DSP_SPILOG=FILE`、`DSP_IOLOGFILE=FILE` | CPU と DSP の間のバイト列を記録 / DSP の I/O の初回アクセスを記録 |
| `DSP_BREAK=addr,..`、`DSP_PROF=1`、`DSP_MEMDUMP=FILE`、`TSIM_WWATCH=lo,hi` | DSP のブレーク（`DSP_BRKT0`、`DSP_BRKALL`、`DSP_BRKMEM`、`DSP_BRKAR`、`DSP_BRKBASE` で表示内容を変えます）、実行回数の集計、メモリの書き出し、メモリ書込みの監視 |

## CI-V

CI-V アドレスは 0x9C です。`CIV_PORT=7374`（操作 UI では `--civ-port`）で tcp 127.0.0.1:7374 を待ち受けます。仮想 COM ポートが必要なソフトは、socat や com0com + com2tcp で TCP に橋渡しします。
周波数の読み出し・設定（03 / 05）とモードの読み出し・設定（04 / 06）は確認済みです。トランシーブを出力させるには、無線機の CI-V トランシーブ設定を有効にする必要があります。

## 試験信号と試験

```sh
uv run --with numpy python src/mkiq.py run 145.0 10 145.1:fm 144.8:am:-10   # run/test_145000000Hz.wav
uv run --with numpy python src/mkee.py run/r113.bin run/ee_normal.bin       # 通常モードで起動する EEPROM
uv run --with numpy python src/rf_test.py                                   # 受信系の試験（PASS / FAIL）
```

`mkdstar.py`（D-STAR）と `mknxdn.py`（NXDN 系の 4FSK）は `siggen.py` を使い、scipy も要ります（`--with scipy`）。
`mkif.py` は SDR なしで DSP を試すための IF 信号を作ります。作ったファイルは `DSP_IFFILE` で DSP に入れます。各スクリプトの使い方は docstring にあります。
