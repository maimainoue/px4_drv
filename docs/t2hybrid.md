# Astrometa T2hybrid の利用

対象は USB `15f4:0135` の Astrometa T2hybrid (CX23102、MN88473、R828D) です。ISDB-C だけを受信します。J.83 Annex B と地上波 (DVB-T/T2) は対象外です。設計と調査の経緯は [設計メモ](20261129_t2hybrid_design.md) と [調査メモ](20261129_t2hybrid_isdbc_investigation.md) を参照してください。実機の確認は Linux だけです。Windows は、仮想マシンへ USB を渡した x64 で確認しました (範囲は「Windows で使う」を参照)。macOS は、同じソースでビルドと自動試験が通りますが、実機の受信は未確認です。

## ファームウェア

復調器 MN88473 のファームウェア `dvb-demod-mn88473-01.fw` (2,271 バイト) は同梱していません。利用者が [linux-firmware](https://git.kernel.org/pub/scm/linux/kernel/git/firmware/linux-firmware.git) などから入手し、`/lib/firmware/` へ置きます。標準の Linux (Debian の `firmware-misc-nonfree` など) が同じ名前で配布している場合は、そのファイルを使えます。

```bash
sudo install -m 0644 dvb-demod-mn88473-01.fw /lib/firmware/
```

`v4l-cx231xx-avcore-01.fw` は、アナログ受信用で、このドライバーは読み込みません。

## Linux で使う

通常の px4_drv のビルドとインストールは [README](../README.md) を参照してください。T2hybrid を挿すと、`/dev/t2hybridvideo0` が作られます (`etc/99-px4video.rules` が `video` グループへ権限を与えます)。チャンネル番号は、既存の ISDB-C と同じ物理チャンネル番号 (recpt1 と同じ 0〜112) です。

### 標準の `cx231xx` との共存

カーネル標準の `cx231xx` も `15f4:0135` を認識します。両方のドライバーが同じ機器を同時に操作すると、片方が書いた GPIO と電源の状態をもう片方が上書きするため、避けます。`cx231xx` が bind するのはインターフェース 1 だけで、このドライバーが受け持つインターフェース 2 とは別です。そのため、`cx231xx` が bind 済みでも `px4_drv` は接続でき、両方が動いてしまいます。

次のどちらかで、`cx231xx` を、この機器についてだけ外します。`cx231xx` 全体を blacklist すると、同じドライバーを使う他の機器が使えなくなるため、お勧めしません。

手動で外す場合 (USB のバス番号とポートは `lsusb -t` で確認します。次は `3-8` の例):

```bash
echo 3-8:1.1 | sudo tee /sys/bus/usb/drivers/cx231xx/unbind
```

挿すたびに自動で外す場合は、udev 規則を `/etc/udev/rules.d/98-t2hybrid.rules` として置きます。

```
ACTION=="bind", SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_interface", DRIVER=="cx231xx", ATTRS{idVendor}=="15f4", ATTRS{idProduct}=="0135", RUN+="/bin/sh -c 'echo %k > /sys/bus/usb/drivers/cx231xx/unbind'"
```

この規則は、`cx231xx` が bind した直後に、その機器のインターフェースだけを unbind します。検証環境 (Debian 13、カーネル 6.12) で、機器の挿し直しのたびに、`cx231xx` が外れ、`px4_usb` が受信機を登録することを確認しました。このとき、`cx231xx` が初期化の途中で外れる瞬間があり、カーネルのログに `r820t ... destroying instance` が出ますが、受信に影響はありませんでした。

`cx231xx` や `mn88473`、`r820t` のモジュールを、機器を接続したまま外す (`rmmod`) と、機器が応答しなくなる事例が調査メモにあります。モジュールを入れ替えるときは、先に機器を切り離してください。

### 選局とロックの待ち

選局は、初回は初期化と校正を含み、約 1〜3 秒かかります。`ptx_chrdev` は ISDB-C のロックを 1 秒で打ち切るため、ロックが遅い回は、選局の ioctl が `EAGAIN` を返しても、少し後にはロックしています。検証環境の実測 (369、441、749 MHz を 45 回) で、選局の ioctl の内にロックしたのは 43 回 (0.83〜1.19 秒) で、残り 2 回は 1.5 秒前後でロックしました。選局に失敗した場合は、`PTX_GET_LOCK_STATUS` の確認か、選局のやり直しをしてください。

### 受信できる周波数

93 MHz から 441 MHz までと、635 MHz、749 MHz が、検証環境で受信できました。479 MHz 以上の多くは、公式 Windows ドライバーでも標準の Linux でも、ほぼ受信できません。詳細は設計メモの「受信できる周波数の範囲」を参照してください。

### ユーザー空間のホスト (DriverHost_PX4、libusb 版)

macOS 版と同じ `DriverHost_PX4` を、Linux の libusb でビルドして使う構成でも、T2hybrid を受信できます (`cmake -S macos -B build`)。ビルド方法と起動の注意は [Linux のユーザーランド版の確認](20261119_linux_userland_host.md) を参照してください。

- **ファームウェア:** `dvb-demod-mn88473-01.fw` を、実行ファイルと同じディレクトリか `/lib/firmware/` へ置きます (`DriverHost_PX4.ini` の `Mn88473Firmware` で名前を変えられます)。
- **カーネルのドライバーとの切り分け:** 同じ機器を、カーネルの `px4_drv` (`px4_usb`) と同時に使えません。ホストを起動する前に、`px4_drv` を外します (`rmmod px4_drv`)。標準の `cx231xx` が bind している場合は、上の手順で外します。ホストは、インターフェース 2 だけを libusb で取ります。
- **チャンネル:** `px4rec C <13〜63> --freq-khz <kHz>` で、ISDB-C の中心周波数を指定します。物理チャンネル番号が 63 を超える UHF の波も、`C 63` に `--freq-khz` で周波数を渡して選局できます。
- **macOS:** 同じソースで、Intel Mac (macOS 11.7.11) でのビルドと自動試験 (ctest 36/36) は通りました。T2hybrid を接続した受信は、未確認です。
- **Windows:** WinUSB の isochronous 転送 (`WinUsb_RegisterIsochBuffer` と `WinUsb_ReadIsochPipeAsap`) を実装し、`DriverHost_PX4` の x64 と x86 のビルドが通ります。INF (`winusb/pkg/inf/Astrometa-T2hybrid.inf`) は、他の機種と同じカタログ (`px4_drv_winusb.cat`) に収録し、署名しています。実機の確認は、仮想マシンへ USB を渡した条件の x64 だけです。この条件で、369 MHz と 441 MHz の往復 12 回と 10 分の受信、開始と停止の 100 回の繰り返し、USB の抜去と再接続で、同期喪失、transport error、continuity error が 0 でした。実機へ直接つないだ Windows、x86、30 分以上の受信は、未確認です。

## Windows で使う

ビルド済みの配布物では、`BonDriver_T2hybrid_64bit` (32 ビットの録画ソフトでは `BonDriver_T2hybrid_32bit`) と `Driver` フォルダーを使います。実機の確認は、仮想マシンへ USB を渡した x64 だけです (範囲は、上の「ユーザー空間のホスト」の Windows の項目を参照)。

1. **ドライバー:** [README](../README.md) の手順で `cert-install.jse` を実行し、自己署名証明書を入れてから、`Driver\Astrometa-T2hybrid.inf` をインストールします。デバイスマネージャーから INF を指定するか、管理者 PowerShell で `pnputil /add-driver Astrometa-T2hybrid.inf /install` を実行します。公式の Astrometa ドライバーから WinUSB へ切り替わり、複合デバイスの全体を WinUSB が受け持つため、公式ドライバーのリモコンとキャプチャは使えなくなります。公式ドライバーへ戻す手順は、実機で確認していません。
2. **ファームウェア:** `dvb-demod-mn88473-01.fw` を、`DriverHost_PX4.exe` と同じフォルダーへ置きます。入手先は、上の「ファームウェア」を参照してください。ファイルが無いと、復調器を初期化できず、受信できません。名前を変えるときは、`DriverHost_PX4.ini` の `[DeviceDefinition26.Config]` の `Mn88473Firmware` を書き換えます。
3. **BonDriver:** 録画ソフトへ `BonDriver_T2hybrid.dll` を指定します。同じフォルダーの `BonDriver_T2hybrid.ini` と `BonDriver_T2hybrid-C.ChSet.txt` が、チャンネルの定義です。チャンネル表は、他の ISDB-C の機種と同じ形式で、中心周波数は物理チャンネル番号から BonDriver が求めます。受信できる周波数は、上の「受信できる周波数」と同じです。

### Windows 版の実装上の注意

- **シリアル番号を読みません:** T2hybrid の `iSerialNumber` は、存在しない文字列を指します。読むと不正な値 (`bLength` と種別が 0xff) が返り、再接続後は読み取りが失敗します。そのため、`DriverHost_PX4` は VID `15f4` と PID `0135` のときだけ、シリアル番号を読みません。他の機種では、不正なシリアルの記述子を異常として扱います。macOS の libusb では、読み取りが失敗しても、受信に影響しません。
- **通常の停止で ISO を取り消しません:** `WinUsb_AbortPipe` で、実行中の isochronous 転送を取り消すと、仮想マシンの USB パススルーでデバイスがリセットされ、以降の制御転送が `ERROR_BAD_COMMAND` (22) で失敗しました。通常の停止では、4 ms の読み取りが自然に終わるのを待ち、1000 ms を過ぎたときだけ取り消します。異常終了の経路では、取り消します。
- **リモートの BonDriver は使えません:** `DriverHost_PX4` の名前付きパイプは、リモートのクライアントを拒否します (`PIPE_REJECT_REMOTE_CLIENTS`)。BonDriver は同じ PC の DriverHost を起動して使うため、別の PC の BonDriver から接続できません。
- **制御転送の失敗:** 失敗したときは、`request_type`、`request`、`value`、`index` と Win32 のエラー番号を `T2hybrid: control transfer failed` としてログへ残します。

内蔵のカードリーダーは無いため、`WinSCard.dll` は配布物に入っていません。B-CAS の処理には、外付けのカードリーダーを使います。

`DriverHost_PX4.ini` の `[DeviceDefinition26.Config]` では、`T2hybridMaxUrbs` (同時に出す isochronous 転送の本数、既定は 4。連続して受けるため、2 から 64 の範囲) と `ReceiverMaxPackets` (受信バッファーの大きさ) を調整できます。

### TVTest での視聴 (検証環境の VM)

検証用の VM (Windows 10、x64) で、TVTest 0.10.0 (64 ビット) から `BonDriver_T2hybrid.dll` を使い、視聴できることを確認しました。B-CAS カードは、VM へ USB で渡した外付けのカードリーダー (SCM SCR3310) に入れ、TVTest の `B25.tvcas` (WinSCard 経由) で復号しました。

- **有料の BS 番組の復号:** CATV 局が BS の番組を ISDB-C (TSMF) へ変換して再送信している搬送波で、スクランブルされた番組 (WOWOW ライブ、1920×1080) を、復号して表示できました。TVTest のステータスバーは、`D 0 / E 0 / S 0`、29.35 dB、26.18 Mbps でした。
- **BS の再送信の範囲:** 受信できるのは、BS を ISDB-C へ変換した再送信 (トランスモジュレーション) です。BS アンテナの IF (1032〜2072 MHz) をそのまま流すパススルーは、チューナーの範囲 (93〜773 MHz) の外で、変調も ISDB-S のため、対象外です。
- **復号が要らない放送:** 検証環境の 25 チャンネルを 5 秒ずつ受信して調べたところ、映像がスクランブルされていない放送は、C16、C45、C52、C53 にありました。C16 は 4K (HEVC)、C45、C52、C53 は MPEG-2 です。C53 は、1440×1080 の映像を ffmpeg で復号して確認しました。この一覧は、検証した CATV 局の編成で、局によって変わります。
- **4K (HEVC) の視聴:** TVTest 同梱の `TVTestVideoDecoder.ax` は MPEG-2 専用です。H.265 のデコーダーが無い Windows では、TVTest が「H.265 デコーダが見付かりません」と表示して、視聴できません。この場合は、H.265 の DirectShow デコーダーを別に入れる必要があります。

視聴の確認は、TVTest のウィンドウで、短い時間だけ行いました。長時間のドロップは、この確認の対象外です。

## 実機で確認した範囲 (Linux)

検証環境は、Debian 13 (カーネル 6.12.118) の仮想マシンへ USB パススルーした T2hybrid です。

- **受信:** 441 MHz の 10 分と 749 MHz の 30 分 (約 5.9 GB) で、同期喪失、transport error、continuity error、不正な adaptation field は、すべて 0 でした。読み出しの間隔は、最大でも 200 ミリ秒以内でした。
- **チャンネル切り替え:** 369、441、749 MHz の 12 回が、すべてロックし、エラーは 0 でした。
- **選局のロック率:** 共通層の選局は、4 周波数 (93、369、441、749 MHz) を各 30 回で 120/120 でした。標準の `cx231xx` の約 5 割と大きく違います。
- **切断:** 受信中の USB の取り外しは、カーネルのログに `BUG` や `WARNING` を出さずに終わり、再接続後に受信できました。
- **ホスト (libusb) 経由:** `DriverHost_PX4` と `px4rec` で、369、441、635、749 MHz を各 3 回 (8 秒、計 12 回) 受信し、すべてロックして、同期喪失と transport error は 0 でした。441 MHz の 60 秒は、26.41 Mbps で同期喪失と TEI が 0 です。選局の所要時間は、周波数の設定まで約 0.34〜0.62 秒、ロックまで約 0.82〜1.45 秒、最初の TS まで約 0.82〜1.45 秒でした。**開始の直後の連続性エラーは、`px4rec` の手順が原因でした。** ISDB-C の `px4rec` は、受信を始めて選局し、ロックの確認と同時に TS が流れ始めた直後に `PURGE` を送っていました。`PURGE` は、TSMF のフィルターの途中のフレームを捨てるため、録画の先頭の約 0.2 秒で、1〜6 件の連続性エラーが出ました (ホストのログで、`Purge()` の直後の最初の出力から出ることを確認。ISO の生データ、同期層、TSMF のフィルター単体は 0 件)。`px4rec` が、ISDB-C のときは、選局の前 (受信を始めた直後) に `PURGE` を送り、選局の後の `PURGE` を省くようにして、**12 回 (369、441、635、749 MHz を各 3 回、8 秒) すべてで、連続性エラー 0 件になりました。** 選局の後の `PURGE` に頼る他の ISDB-C の受信機 (PX-MLT 系など) では、この変更の影響を確認していません。
- **復調器のファームウェアの転送:** 復調器をダウンロード待ち (レジスタ 0xf5 のビット 0 が 1) に入れてから、共通層で転送する手順を 24 回実行し、すべてでパリティ検査が通り、その後の選局がロックしました。

### 未確認

- **機器の電源を入れた直後からの開始:** 検証では、USB のリセットや電源関連のレジスタ操作では、復調器のファームウェアが消えませんでした。ファームウェアを入れ替える転送の手順は確認できましたが、電源投入直後の機器全体の初期化は、確認していません。
- **仮想マシン以外の環境:** 検証は、仮想マシン上で USB パススルーしたものだけです。ISO の URB を取り消すとき、仮想マシンの xHCI が `ERROR Transfer event TRB DMA ptr not part of current TD` を出します。標準の `cx231xx` でも出ており、このドライバー固有の問題ではありませんが、実機への直結では確認していません。
- **条件:** 64QAM の ISDB-C、スクランブル番組の復号、30 分を超える受信、複数台の同時使用、定期処理 (公式の約 0.93 秒周期の状態取得) の受信中の実行。
- **カード:** 内蔵カードリーダーはありません。
- **Windows:** 実機へ直接つないだ環境、x86、30 分以上の受信が未確認です。
- **macOS:** ビルドと自動試験は確認済みです。T2hybrid を接続した受信、開始と停止の繰り返し、抜去と再接続、Apple Silicon と macOS 12 以降は、未確認です。
