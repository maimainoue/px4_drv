# PIX-DT181-PU0 の pcscd 経路 (ソケット方式 IFD ハンドラーの Linux 対応) 設計メモ

Issue #2 への対応。構造を変える前に、方式と維持する契約をここへ記録する。

## 背景

PIX-DT181-PU0 はユーザー空間ホスト専用の機種で、カーネルモジュールは対応していない。
このため、カーネルが作る `/dev/px4card/<ID>` を前提にした Linux 版 IFD ハンドラー
(`pcsc/ifdhandler.cpp`) からは pcscd 経由で届かない。

macOS 版の IFD ハンドラー (`pcsc/ifdhandler_macos.cpp`) は、起動中の DriverHost_PX4 の
カードパイプ (Unix ソケット `px4_card_pipe.sock`) へ PC/SC の操作を委譲する方式で、
IFD ハンドラー自体は機種非依存にできている。カードパイプのサーバー (CardServer) は
Linux 版のユーザー空間ホストでも同じ契約で動くため、この方式を Linux で使えるように
すれば、DT181 を含むユーザー空間専用の機種を pcscd 経由で扱える。

## 決めたこと

### D1. ソケット方式のソースは macOS / Linux で共有する

`pcsc/ifdhandler_macos.cpp` を `pcsc/ifdhandler_socket.cpp` へ改名し、両 OS の
ビルドで使う。OS 差は次の 4 点に閉じ込め、選択ロジックと IFD の状態遷移は共有する。

- ヘッダー: macOS は Apple の PCSC フレームワークの宣言、Linux は pcsc-lite の
  `<ifdhandler.h>` を使う。
- SIGPIPE: macOS は `SO_NOSIGPIPE`、Linux は `send()` の `MSG_NOSIGNAL` で抑える。
  どちらも、カードパイプの切断をシグナルではなく戻り値で扱うためのものである。
- ログ: macOS は syslog、Linux は pcsc-lite の `Log*` (カーネル方式と同じ) を使う。
- USB 機器の列挙: macOS は IOKit を使う。Linux の pcscd は
  `IFDHCreateChannelByName` の DeviceName に USB のバス番号とデバイス番号を必ず
  含める (`usb:<VID>/<PID>:libudev:<IF>:/dev/bus/usb/<BUS>/<DEV>`) ため、
  機種名だけから個体を選ぶ分岐は Linux では使わない。Linux の選択は、
  バス:アドレスのハッシュでの照合 → 候補が 1 台だけのときの選択 → 失敗、の順とする。
  ホスト側のリーダー名の ID は libusb のデバイスパス (`<BUS>:<ADDRESS>`) の
  FNV-1a ハッシュで、IFD 側の `HashDevicePath` と同じ計算であることを
  `macos/src/DriverHost_PX4/device_base.cpp` で確認した。

### D2. Linux ではバンドルを分ける

pcscd は Info.plist の VID/PID が一致するバンドルの IFD ハンドラーを読み込む。
DT181 の VID/PID をカーネル方式の `Info.plist` へ加えると、カーネル方式の
ハンドラーが割り当てられて `/dev/px4card` を探し続け、登録に失敗する。
そのため Linux ではソケット方式専用のバンドルを分ける。

- バンドル: `ifd-px4-sock.bundle`、ライブラリは `libifd-px4-sock.so`、
  登録は `pcsc/Info-sock.plist`。
- `Info-sock.plist` へ登録するのは、ユーザー空間ホスト専用でカーネルモジュールが
  対応していない機種だけとする。現時点では PIX-DT181-PU0 (06b8:102b) のみ。
  カーネル方式と VID/PID が重なる登録は置かない (どちらのハンドラーが割り当て
  られるか曖昧になるため)。
- カーネル方式の `libifd-px4.so` と `Info.plist` には手を入れない。既存機種の
  検証済みの経路を、この変更の影響範囲から外すためである。

### D3. DT181 をリーダー登録へ加える

- `Info-sock.plist` (Linux ソケット方式) と `Info-macos.plist` (macOS) の両方へ、
  06b8:102b と `PIXELA PIX-DT181-PU0 Smart Card Reader` を加える。
- ハンドラーの `READER_PREFIXES` と `MODEL_USB_IDS` へ DT181 を加える
  (リーダー名の ID 抽出と、macOS の機種名分岐で必要)。
- macOS の実機確認は今回の対象外で、登録とビルドまでを行う。確認範囲は
  `docs/devices/dt181.md` の未確認へ残す。

## 受け入れ条件 (Issue #2、VM 101 の実機)

- pcscd に IFD ハンドラーを登録し、`pcsc_scan` でリーダーと ATR `3B 80 01 81`
  (合成値) が見える。
- `SCardTransmit` で `90 32` が SW `9000` とカード ID を返す。
- pcscd がリーダーを開いている間も、受信中の TS にドロップが出ない
  (`pcsc/README.md` の要件)。

## 試験

- `make -C pcsc` で両方式のハンドラーがビルドできること、`make -C pcsc check`
  (既存の試験 + Info.plist 類の検査) が通ること。検査には、DT181 が
  `Info-sock.plist` と `Info-macos.plist` にあり、カーネル方式の `Info.plist`
  には無いことの確認を加える。
- 実機確認は受け入れ条件の 3 点を VM 101 で行う。

## レビュー対応 (2026-12-27)

上流 PR #49 への maimainoue 氏のレビュー (WSL2 + usbipd、pcsc-lite 2.0.3 の
実機で基本動作を確認済み) で再現した 3 件へ対応した。

1. **Debian 13 の pcscd からカードパイプへ接続できない**: pcscd.service の
   `PrivateTmp=yes` で `/tmp` が隔離される。ソケットの既定場所は macOS を含む
   既存の契約 (PX4_RUNTIME_DIR 未指定なら /tmp) のため変えず、両方へ
   `PX4_RUNTIME_DIR=/run/px4` を指定する手順 (レビューで動作確認済み) を
   `pcsc/README.md` の Linux の節へ記載した。
2. **別の機種のリーダーへ接続する**: Linux では DeviceName からバス:アドレスを
   読み取れた時点で個体が確定するため、一致するリーダーが一覧に無ければ
   NOT_YET で待ち、候補が 1 台だけでも選ばないようにした。単一候補への
   フォールバックは、バス:アドレスを読み取れない場合 (macOS の機種名分岐を
   含む) に限る。
3. **ホストの起動順と再起動でリーダーが使えなくなる**: 接続が切れた後の操作で
   カードパイプへ再接続し、登録済みと同じ名前のリーダーを選び直す処理を
   `Exchange` へ入れた (終了処理の DISCONNECT と初回の選択は再接続しない)。
   登録自体に失敗する pcscd 先行起動のケースは、pcscd が IFD の登録を
   やり直さないため、README へ起動順と pcscd 再起動の手順を記載した。

あわせて、`build_pcsc_deb.sh` の依存ライブラリと glibc 版の検査を
`libifd-px4-sock.so` へ広げ、パッケージ説明を両方式の記述へ直した。
選択と再接続の振る舞いは `pcsc/tests/ifdhandler_socket_test.cpp`
(模擬のカードサーバーで受ける) で固定し、`make -C pcsc check` へ加えた。

## 再接続後の電源の入れ直し

`bc135db` の再接続では、状態確認 (約 0.4 秒間隔) より先に APDU が切断に当たり、
次の状態確認までに DriverHost_PX4 が戻ると、pcscd はエラーを一度も受け取らなかった。
pcscd はカードの電源を入れ直さず、ハンドラーは電源断のままのため、接続を開いた
アプリケーションは `SCardReconnect` を繰り返しても復帰しなかった。PIX-DT181-PU0 の
実機では、ホストの再起動 10 回のうち 4 回で起きた。

電源投入中の切断を記録し、次の `IFDHICCPresence` で一度だけエラーを返す。
pcsc-lite は状態確認のエラーの後にカードを検出すると電源を入れ直すため、
この経路で状態がそろう。状態確認が先に切断に当たった場合と、電源を切った後の
切断では、追加のエラーを返さない。

電源を入れ直した後、約 0.4 秒の間にカードが使われないと、pcsc-lite は
`IFD_POWER_DOWN` を呼ぶ。開いたままのハンドルの `SCardReconnect(LEAVE)` は電源を
入れずに `IFDHSetProtocolParameters` を呼ぶため、ここで拒否すると復帰できない。
このハンドラーの電源断は DriverHost_PX4 との接続を保つ論理的な状態のため、
プロトコルの設定を受け付けて電源投入の状態へ戻す。接続が切れた場合は、
`IFDHPowerICC` を通るまで受け付けない。
