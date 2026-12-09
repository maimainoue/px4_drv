# px4_drv のインストールとアンインストール (macOS)

macOS 版 DriverHost_PX4 の手順です。対応機種と概要は [README に戻る](../README.md) を参照してください。

## インストール (macOS)

macOS 版は、ユーザー空間デーモン `DriverHost_PX4` として動作します。  
デーモンが起動すると、UNIX ドメインソケット (`/tmp/px4_ctrl_pipe.sock`, `/tmp/px4_data_pipe.sock`) 経由でチューナーの制御・TS データの取得が可能になります。

あわせて、デーモンのクライアントとして機能する `px4rec` コマンドも同時にビルドされます。  
`px4rec` は録画した TS データを stdout または指定ファイルに出力するシンプルなコマンドラインツールで、Linux の `recpt1` に相当する役割を担います。

受信ソケットの予期しない切断、出力の書き込み、B25 処理または受信停止が失敗した場合、`px4rec` はエラーを標準エラー出力へ記録し、非ゼロの終了コードを返します。指定時間の終了や終了シグナルによる停止は、後処理が成功すれば終了コード 0 です。
`DriverHost_PX4` は、USB の TS 受信転送がすべて異常終了して受信を続けられなくなった場合、受信済みのデータを送り終えてからデータソケットを閉じます。録画クライアントは無受信が続く状態ではなく切断として検知でき、`px4rec` は上記の予期しない切断として非ゼロで終了します。一部の転送だけが異常終了した場合は、残りの転送で受信を続けます。PX-W3U4 や PX-MLT5PE など、複数のチューナーが1つの USB 受信を共有する機種で異常終了した後は、全チューナーの受信を閉じるまで追加の受信開始が失敗し、`px4rec` は非ゼロで終了します。
`-i`、`-d` とチャンネル番号には整数を指定します。未知のオプションや余分な引数はエラーになり、`-` で始まる出力ファイル名は `./-name` のように指定できます。

`DriverHost_PX4` は、macOS のドライバから USB デバイスを切り離して取得するため、**root 権限 (`sudo`) で起動する必要があります**。
デーモンが作成するソケットは全ユーザーが接続できるため、`px4rec` や Mirakurun は一般ユーザーのままで利用できます。

`px4rec` は、制御ソケットに接続できない場合に、同じディレクトリに配置された `DriverHost_PX4` を自動起動してから再接続を試みます。
ただし、自動起動されるデーモンは `px4rec` と同じユーザーで動くため、`px4rec` を一般ユーザーで実行している場合はチューナーを取得できません。**デーモンはあらかじめ `sudo` または launchd で起動しておいてください。**

> [!IMPORTANT]
> **Linux の `/dev/px4video*` との互換性について**
>
> Linux ドライバは `ioctl()` によって制御するキャラクタデバイスを提供しますが、macOS ではユーザー空間からカーネル拡張なしに `/dev/*` デバイスノードを作成することはできません。  
> このため、`recpt1` や `recisdb` などの既存 Linux バイナリをそのまま macOS で使用することはできません。
>
> 代わりに、同梱の `px4rec` コマンドを `recpt1` の代わりに使用するか、`mirakurun` の `command:` 設定に `px4rec` を指定することで、同等の機能を利用できます。

### 1. 前提条件のインストール

[Homebrew](https://brew.sh/) がインストールされている必要があります。

	$ xcode-select --install            # Xcode コマンドラインツール (未インストールの場合)
	$ brew install cmake libusb

### 2. ソースコードの取得とビルド

リリースには、Apple Silicon 用 (`px4_drv_macos_arm64.tar.gz`) と Intel Mac 用 (`px4_drv_macos_x86_64.tar.gz`) のビルド済みアーカイブも添付されます。アーカイブの実行ファイルは Homebrew の libusb を利用するため、使う場合も `brew install libusb` が必要です。ソースからビルドする場合は次の手順に従ってください。

	$ git clone https://github.com/stuayu/px4_drv.git
	$ cd px4_drv
	$ cmake -S macos -B macos/build -DCMAKE_BUILD_TYPE=Release
	$ cmake --build macos/build

以降のコマンドは、すべてリポジトリのルート (`px4_drv/`) で実行します。

Linux でも、カーネルモジュールを使わずに、同じユーザーランド版 (`libusb` 経由) を、確認用にビルドして動かせます (`libusb-1.0-0-dev` と `libpcsclite-dev` が必要)。常用する構成ではありません。手順と確認範囲は [Linux のユーザーランド版の確認](20261119_linux_userland_host.md) を参照してください。

ビルドが成功すると `macos/build/` に次のファイルが生成されます。

| ファイル | 内容 |
| --- | --- |
| `DriverHost_PX4` | デーモン本体 |
| `px4rec` | 録画コマンド |
| `DriverHost_PX4.ini` | 設定ファイル (ビルド時に自動でコピーされる) |
| `isdbt_rio.inp` | Siano RIO 用ファームウェア (ビルド時に自動でコピーされる) |
| `LICENCE.siano` | Siano RIO 用ファームウェアの再配布条件 |

### 3. ファームウェアの配置

`it930x-firmware.bin` を `macos/build/` に置きます。ファームウェアは自動ではコピーされません。
リポジトリに同梱している抽出済みのファームウェアを使う場合は、次のコマンドだけで完了です。
GitHub Releases の macOS アーカイブには、このファームウェアも含まれます。

	$ cp etc/it930x-firmware.bin macos/build/

公式ドライバから自分で抽出する場合は、同梱ファームウェアをコピーする代わりに次を実行します。

	$ make -C fwtool
	$ curl -L -o pxw3u4_BDA_ver1x64.zip http://plex-net.co.jp/plex/pxw3u4/pxw3u4_BDA_ver1x64.zip
	$ unzip -oj pxw3u4_BDA_ver1x64.zip pxw3u4_BDA_ver1x64/PXW3U4.sys && rm pxw3u4_BDA_ver1x64.zip
	$ ./fwtool/fwtool PXW3U4.sys macos/build/it930x-firmware.bin && rm PXW3U4.sys

### 4. 動作確認

インストールする前に、ビルドしたものが動くことを確認します。チューナーを接続し、`sudo` を付けてデーモンを起動します。

	$ sudo ./macos/build/DriverHost_PX4

`DriverHost_PX4 started. (resident)` と表示され、`libusb_claim_interface() failed` が出ていなければ、チューナーを取得できています。
デーモンを動かしたまま別のターミナルを開き、地上波の物理チャンネル (下の例では 27) を 10 秒録画します。

	$ cd px4_drv
	$ ./macos/build/px4rec -d 10 T 27 test.ts
	$ ls -l test.ts

`test.ts` が 20 MB 前後のサイズで作られていれば受信できています。チャンネル番号は、お住まいの地域で受信できる物理チャンネルに置き換えてください。確認が済んだら、デーモンを起動したターミナルで `Ctrl-C` を押して終了します。

### 5. デーモンの起動

常用する場合は、下の「[システムへインストールして launchd で起動](#システムへインストールして-launchd-で起動)」の手順で登録してください。Mac の起動時に root 権限で自動的に起動します。

`DriverHost_PX4` は root 権限で起動します。一般ユーザーで起動してもプロセスは動きますが、チューナーを取得できず、ログに `libusb_claim_interface() failed` と表示されます。

`px4rec` 実行時に `DriverHost_PX4` が起動していなければ、同じディレクトリにある `DriverHost_PX4` が自動起動されますが、`px4rec` と同じユーザーで動きます。`px4rec` を `sudo` で実行した場合に限り、自動起動されたデーモンがチューナーを取得でき、`px4rec` の終了後も常駐し続けます。

#### 手動起動

デーモンを手動で起動する場合は、`sudo` を付けて実行します。バックグラウンドで起動するとパスワードを入力できないため、先に `sudo -v` で認証を済ませておきます。

	$ sudo -v
	$ sudo ./macos/build/DriverHost_PX4 &

標準出力と標準エラー出力をログへ保存する場合は、次のように起動します。

	$ sudo nohup ./macos/build/DriverHost_PX4 \
	    > /tmp/DriverHost_PX4.log 2>&1 &

`DriverHost_PX4.ini`、`isdbt_rio.inp`、`LICENCE.siano` はビルド時に `macos/build/` へ自動でコピーされます。`it930x-firmware.bin` は実行ファイルと同じ `macos/build/` に手動で配置します。実行時のカレントディレクトリは実行ファイルのディレクトリへ変更されるため、別のディレクトリから絶対パスで起動しても、この配置関係は維持されます。

#### 起動オプション

| オプション | 説明 |
| --- | --- |
| `-t <秒>`, `--idle-timeout=<秒>` | 接続がない状態がこの秒数続いたときに終了する (既定値: `0` = 終了せず常駐) |
| `-r`, `--resident` | クライアントが接続していなくても終了せず常駐する (`--idle-timeout=0` と同じ。既定の動作) |
| `-h`, `--help` | 使い方を表示する |

既定では、クライアントが接続していなくてもデーモンは終了せず常駐します。

使っていないときはデーモンを終了させたい場合は、無接続のまま待つ秒数を指定します。次の例では、最後のクライアントが切断されてから 300 秒後に終了します。

	$ sudo ./macos/build/DriverHost_PX4 --idle-timeout=300 &

デーモンは `SIGINT` または `SIGTERM` で終了処理を開始し、受信の停止とソケットの削除を行ってから終了します。`kill -9` で停止すると、この後始末を行いません。

	$ sudo kill $(pgrep -f macos/build/DriverHost_PX4)

#### デーモンの動作

デーモンは次の UNIX ドメインソケットを作成します。

| 用途 | ソケット |
| --- | --- |
| チューナー制御 | `/tmp/px4_ctrl_pipe.sock` |
| TS データ取得 | `/tmp/px4_data_pipe.sock` |

ソケットのパーミッションは `0666` で、この Mac にログインできるユーザーであれば誰でもチューナーを利用できます。

既定では、接続の有無にかかわらずデーモンは終了しません。`--idle-timeout` に 1 以上の秒数を指定した場合に限り、最後のクライアントが切断されてから 1 秒間隔で接続数を確認し、無接続のまま指定した秒数が経過したときに終了します。制御接続またはデータ接続が 1 つでも残っている間は終了しません。複数の `px4rec` や Mirakurun の録画処理から同時に接続できます。

同じデーモンを複数起動することはできません。2つ目のプロセスはロックファイル `/tmp/px4_drv_host.lock` で既存プロセスを検出し、終了します。

制御・データ・カードソケットとロックファイルの配置先は `PX4_RUNTIME_DIR` で変更できます。
指定先のディレクトリはデーモン起動前に作成してください。未指定時は従来どおり `/tmp` を使用します。
recisdb-proxy から接続する場合は、`px4daemon:` の `@` に同じディレクトリの `px4_ctrl_pipe.sock` を指定し、
`PX4_CARD_SOCKET` に `px4_card_pipe.sock` のパスを設定してください。
`px4rec` も同じ `PX4_RUNTIME_DIR` を参照するので、デーモンと同じ値を設定して実行します。

#### システムへインストールして launchd で起動

ビルドした一式を root 所有のディレクトリへインストールし、LaunchDaemon として登録します。Mac の起動時に root 権限で起動し、ログインしていなくても動作します。異常終了したときは launchd が再起動します。

root で動かす実行ファイルを一般ユーザーが書き換えられる場所 (ホームディレクトリ以下の `macos/build/` など) に置いたまま登録すると、そのユーザーが root 権限を得られてしまいます。必ず root 所有のディレクトリへコピーしてください。

**1. ファイルのインストール**

	$ sudo mkdir -p /usr/local/px4_drv
	$ sudo cp macos/build/DriverHost_PX4 macos/build/px4rec macos/build/DriverHost_PX4.ini macos/build/isdbt_rio.inp macos/build/LICENCE.siano macos/build/it930x-firmware.bin /usr/local/px4_drv/
	$ sudo chown -R root:wheel /usr/local/px4_drv
	$ sudo chmod 755 /usr/local/px4_drv /usr/local/px4_drv/DriverHost_PX4 /usr/local/px4_drv/px4rec
	$ sudo chmod 644 /usr/local/px4_drv/DriverHost_PX4.ini /usr/local/px4_drv/isdbt_rio.inp /usr/local/px4_drv/LICENCE.siano /usr/local/px4_drv/it930x-firmware.bin

**2. LaunchDaemon の作成**

次のコマンドをそのまま貼り付けると、`/Library/LaunchDaemons/io.px4.DriverHost_PX4.plist` が作成されます。

	$ sudo tee /Library/LaunchDaemons/io.px4.DriverHost_PX4.plist > /dev/null <<-'EOF'
	<?xml version="1.0" encoding="UTF-8"?>
	<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN"
	  "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
	<plist version="1.0">
	<dict>
	  <key>Label</key>
	  <string>io.px4.DriverHost_PX4</string>
	  <key>ProgramArguments</key>
	  <array>
	    <string>/usr/local/px4_drv/DriverHost_PX4</string>
	  </array>
	  <key>WorkingDirectory</key>
	  <string>/usr/local/px4_drv</string>
	  <key>RunAtLoad</key>
	  <true/>
	  <key>KeepAlive</key>
	  <dict>
	    <key>SuccessfulExit</key>
	    <false/>
	  </dict>
	  <key>ThrottleInterval</key>
	  <integer>30</integer>
	  <key>StandardOutPath</key>
	  <string>/var/log/DriverHost_PX4.log</string>
	  <key>StandardErrorPath</key>
	  <string>/var/log/DriverHost_PX4.error.log</string>
	</dict>
	</plist>
	EOF

LaunchDaemon の plist は、所有者が root、パーミッションが `644` でなければ読み込まれません。

	$ sudo chown root:wheel /Library/LaunchDaemons/io.px4.DriverHost_PX4.plist
	$ sudo chmod 644 /Library/LaunchDaemons/io.px4.DriverHost_PX4.plist
	$ plutil -lint /Library/LaunchDaemons/io.px4.DriverHost_PX4.plist

**3. 登録と起動**

手動で起動したデーモンが残っている場合は、先に停止します。

	$ sudo pkill DriverHost_PX4
	$ sudo launchctl bootstrap system /Library/LaunchDaemons/io.px4.DriverHost_PX4.plist

**4. 確認**

	$ sudo launchctl print system/io.px4.DriverHost_PX4 | grep -E 'state|pid|last exit'
	$ ls -l /tmp/px4_ctrl_pipe.sock /tmp/px4_data_pipe.sock
	$ cat /var/log/DriverHost_PX4.log /var/log/DriverHost_PX4.error.log
	$ /usr/local/px4_drv/px4rec -d 10 T 27 test.ts

`state = running` と表示され、ソケットが 2 つ存在し、`px4rec` で録画できれば完了です。以降は Mac を再起動しても自動的に起動します。

デーモンは既定で常駐するため、起動オプションは不要です。`KeepAlive` の `SuccessfulExit` を `false` にしているので、launchd が再起動するのは異常終了したときだけです。`kill` による正常終了や、すでに別の `DriverHost_PX4` が動いていて二重起動を検出した場合 (どちらも終了コード 0) は再起動しません。`KeepAlive` を単に `true` にすると、手動起動したデーモンが残っている間、launchd が起動と終了を繰り返します。`ThrottleInterval` は、ファームウェアの配置漏れなどで起動に失敗し続けたときの再起動間隔 (秒) です。

- plist を書き換えたときは、いったん `bootout` してから `bootstrap` し直します
- デーモンだけを再起動するときは `sudo launchctl kickstart -k system/io.px4.DriverHost_PX4` を使います
- ビルドし直したときは、「1. ファイルのインストール」のコマンドをもう一度実行してから再起動します
- Mirakurun の `command:` には `/usr/local/px4_drv/px4rec` を指定します

停止と登録解除:

	$ sudo launchctl bootout system/io.px4.DriverHost_PX4

録画中に停止すると TS が途中で終了します。録画処理を先に終了し、クライアントが切断されたことを確認してから停止します。
#### tmux で起動

ターミナルを閉じても動作させ、ログを確認したい場合は tmux を使用します。

	$ tmux new-session -d -s px4-driver \
	    'sudo ./macos/build/DriverHost_PX4 2>&1 | tee /tmp/DriverHost_PX4.log'
	$ tmux attach -t px4-driver   # パスワードを求められていたら入力する

デタッチは `Ctrl-b` の後に `d` です。セッションとデーモンの状態は次で確認できます。

	$ tmux has-session -t px4-driver
	$ ls -l /tmp/px4_ctrl_pipe.sock /tmp/px4_data_pipe.sock

デーモンは既定で常駐するため、クライアントが切断されてもソケットは残ります。`--idle-timeout` を指定して起動した場合に限り、無接続が続くとデーモンが終了してソケットが消えます。

#### 起動確認とトラブルシューティング

ソケットだけでなく、プロセスとログを確認します。

	$ pgrep -af DriverHost_PX4
	$ ls -l /tmp/px4_ctrl_pipe.sock /tmp/px4_data_pipe.sock
	$ tail -f /tmp/DriverHost_PX4.log

ソケットが存在してもプロセスが動いていなければ、前回の異常終了で残ったソケットの可能性があります。プロセスが存在しないことを確認してから、対象ファイルだけを削除し、再起動します。

	$ sudo rm -f /tmp/px4_ctrl_pipe.sock /tmp/px4_data_pipe.sock /tmp/px4_drv_host.lock
	$ sudo ./macos/build/DriverHost_PX4

起動時に `DriverHost_PX4.ini` または `it930x-firmware.bin` を読み込めない場合は、配置とファイル名を確認します。USB デバイスを認識できない場合は、USB 接続、対応機種、ログのエラーを確認します。

ログに `libusb_claim_interface() failed: LIBUSB_ERROR_ACCESS` や「USB デバイスを取得する権限がありません」と表示される場合は、デーモンを root 権限で起動していません。いったん停止し、`sudo` を付けて起動し直してください。`could not open lock file` と表示される場合は、別のユーザー (root) で起動したデーモンがすでに動いています。

### 6. 録画 (px4rec)

`px4rec [options] T|S|C|J <channel> [output|-]` で TS データを録画できます。macOS 版の ISDB-C は実験的な対応です。選局と TSMF の TS の選択は WinUSB 版と共通の処理を使いますが、macOS での長時間受信と J.83B の実機受信は未検証です。

> [!NOTE]
> 接続されているチューナーが対応していない系統を指定した場合は `OPEN failed` で終了します。  
> また、アンテナが未接続・無信号・受信条件不一致の場合は `TUNE failed` で終了します。

	# 地上波 (ISDB-T) 27ch を 60 秒録画してファイルに保存
	$ ./macos/build/px4rec -d 60 T 27 output.ts

	# 衛星受信対応チューナーで、BS トランスポンダ 3 を stdout に出力 (パイプで他ツールへ渡す場合)
	$ ./macos/build/px4rec S 3 - | ffplay -i -

	# B-CAS カードで B25 デスクランブルを行いながら録画 (--b25 オプション)
	$ ./macos/build/px4rec --b25 -d 60 T 13 output_decoded.ts

	# CATV C13 を 60 秒録画 (ISDB-C、変調方式は復調器が判別)
	$ ./macos/build/px4rec -d 60 C 13 cable.ts

	# 中心周波数を直接指定し、補正値を加える
	$ ./macos/build/px4rec --freq-khz 473000 --freq-offset -1 C 13 relay.ts

	# TSMF で多重された C52 の2本目の TS (TS1) を録画
	$ ./macos/build/px4rec --tsmf 1 C 52 stream.ts

	# J.83B の H001 (channel number 1) を録画
	$ ./macos/build/px4rec -d 60 J 1 h001.ts

	# 地域別に H026 を +4 MHz ずらした 259.75 MHz で録画
	$ ./macos/build/px4rec --freq-khz 259750 J 26 h026_shifted.ts

オプション一覧:

| オプション | 説明 |
| --- | --- |
| `-i N` | 使用するチューナーのインデックス (0 始まり、デフォルト: -1 = 最初の空きチューナー) |
| `-d N` | 録画時間を秒で指定 (省略すると SIGTERM/Ctrl+C まで継続) |
| `--b25` | B-CAS カードを使って ARIB STD-B25 のデスクランブル処理を行う (macOS の PC/SC フレームワーク経由) |
| `--freq-khz kHz` | C/J 用。中心周波数を直接指定。C は 1〜4294967295 kHz、J は 90000〜770000 kHz |
| `--freq-offset kHz` | C/J 用。中心周波数への補正値 (符号付き32bit整数、既定 0)。補正後は C が 1〜4294967295 kHz、J が 90000〜770000 kHz |
| `--tsmf 0-14` | C 専用。TSMF のヘッダーに載っている有効な TS のうち、0 から数えて何番目を受信するか (既定 0) |
| `--help` / `-h` | usage を表示 |
| `T` / `S` / `C` / `J` | ISDB-T (地上波) / ISDB-S (衛星) / ISDB-C (CATV トラモジ) / J.83 Annex B |
| チャンネル | T: 物理チャンネル番号 13–62 / S: トランスポンダ番号 0–11 (BS), 12–23 (CS110) / C: CATV Cチャンネル番号 13–63 / J: H001–H105 を表す番号 1–105 |
| 出力先 | ファイルパス、または `-` (標準出力、省略時も標準出力) |

ISDB-C の C13〜C22 は物理チャンネル3〜12、C23〜C63 は物理チャンネル22〜62に対応します。中心周波数は `93000 + 物理チャンネル × 6000` kHzで、物理チャンネル12だけ2000 kHzを加算します。UHF/VHF帯の再送信などでは `--freq-khz` で中心周波数を指定できます。直接指定時も Cチャンネル番号13〜63が必要です。

C 専用オプションを T/S と併用した場合と、値が範囲外の場合は、選局前にエラーになります。TSMF を使わない搬送波では `--tsmf 0` (既定) だけが受信でき、TS1 以降の指定は選局に失敗します。TSMF のヘッダーで分割 TLV と示された TS は、TLV を取り出して出力するため、TS 用の復号処理である `--b25` とは併用できません。

> [!NOTE]
> `--b25` を使用する場合は、macOS に接続された PC/SC 対応 IC カードリーダーに B-CAS カードを挿入してください。  
> macOS の PC/SC フレームワーク (`PCSC.framework`) を使用するため、追加のドライバやライブラリは不要です。

torne、PIX-DT295、GV-MVP/XZ の内蔵カードスロットを macOS の PC/SC アプリケーションで使う場合は、[macOS / Linux 用 IFD ハンドラー](../pcsc/README.md)を導入してください。DriverHost_PX4 を先に起動しておく必要があります。

### 7. mirakurun との連携

`mirakurun` の設定ファイル (`tuners.yml`) に以下のように記述することで、mirakurun 経由で EPGStation や Chinachu から利用できます。

`DriverHost_PX4` はあらかじめ launchd (または `sudo`) で起動しておき、`command:` には `px4rec` の絶対パスを指定してください。
Mirakurun を一般ユーザーで動かしている場合、`px4rec` からの自動起動ではチューナーを取得できません。

```yaml
- name: PX4-T1
  types:
    - GR
  command: /path/to/px4rec T <ch>

- name: PX4-S1
  types:
    - BS
    - CS
  command: /path/to/px4rec -i 1 S <ch>
```

### 8. 確認

デーモンが起動すると、UNIX ドメインソケットが作成されます。

	$ ls /tmp/px4_ctrl_pipe.sock /tmp/px4_data_pipe.sock
	/tmp/px4_ctrl_pipe.sock  /tmp/px4_data_pipe.sock

ソケットファイルが存在していれば、デーモンは起動しています。チューナーを取得できているかは、ログに `libusb_claim_interface() failed` が出ていないことで確認します。


## アンインストール (macOS)

### 1. デーモンの停止

launchd に登録している場合は、先に登録を解除します。

	$ sudo launchctl bootout system/io.px4.DriverHost_PX4
	$ sudo rm /Library/LaunchDaemons/io.px4.DriverHost_PX4.plist

実行中の `DriverHost_PX4` プロセスを停止します。

	$ sudo pkill DriverHost_PX4

### 2. ファイルの削除

	$ rm -rf macos/build
	$ sudo rm -rf /usr/local/px4_drv   # launchd 用にコピーした場合
