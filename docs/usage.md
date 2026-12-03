# 受信方法と診断ログ

受信方法 (ISDB-C、J.83B を含む)、LNB 電源、診断ログの手順です。概要は [README に戻る](../README.md) を参照してください。

## 受信方法

### Windows

チューナーの機種に応じた BonDriver とその設定ファイルを配置し、TVTest や EDCB などの BonDriver に対応したソフトウェアで使用することで、TS データを受信することが可能です。

BonDriver は専用のものが必要になるため、公式 (Jacky版) BonDriver や radi-sh 氏版 BonDriver_BDA と併用することはできません。

### macOS

`DriverHost_PX4` デーモンを起動した状態で、または `px4rec` に同梱された自動起動機能を通じて、UNIX ドメインソケット (`/tmp/px4_ctrl_pipe.sock`, `/tmp/px4_data_pipe.sock`) を経由し、Windows WinUSB 版と同一のコマンドプロトコルで通信することで、TS データを受信することが可能です。

macOS のソケットはバイトストリームのため、コマンドは受信単位ではなくコマンド種別と要素数から求めた長さで区切られます。コマンド構造体は macOS 側の ABI を使用し、`wchar_t` を含む構造体のバイト配置は Windows と異なります。

### Linux

recpt1 や [BonDriverProxy_Linux](https://github.com/u-n-k-n-o-w-n/BonDriverProxy_Linux) 等の PT シリーズ用 chardev ドライバに対応したソフトウェアを使用することで、TS データを受信することが可能です。  
recpt1 は、PLEX 社より配布されているものを使用する必要はありません。

BonDriverProxy_Linux と、PLEX PX-MLT5PE や e-Better DTV02A-1T1S-U などのデバイスファイル1つで ISDB-T と ISDB-S のどちらも受信可能なチューナーを組み合わせて使用する場合は、BonDriver として BonDriverProxy_Linux に同梱されている BonDriver_LinuxPT の代わりに、[BonDriver_LinuxPTX](https://github.com/nns779/BonDriver_LinuxPTX) を使用してください。

## ケーブルテレビ (ISDB-C) / スカパー！プレミアムサービス光 (J.83B) の受信

**v0.7.0 以降、PX-MLT 系チューナー (PX-MLT5PE / PX-MLT8PE / DTV02A-4TS-P / DTV02A-5TS-P) なら、地上波や BS/CS に加え、ケーブルテレビ (ISDB-C) とスカパー！プレミアムサービス光 (J.83 Annex B) を受信できるようになりました！**

- ISDB-C (J.83 Annex C): ケーブルテレビ局が地上波・地上波 (区域外再送信)・BS・専門チャンネルをトランスモジュレーション方式で再送信する放送
  - 実装にあたり、実際に PX-MLT5PE とケーブルテレビ（イッツコム）の環境で動作確認を行っています。
- J.83 Annex B: フレッツ・テレビなどの光回線経由で送られる「スカパー！プレミアムサービス光」の放送
  - スカパー！プレミアムサービス光は、ユーザーの環境でチャンネルスキャン・受信が正常に行えたと報告を受けています。

### Windows

`BonDriver_PX-MLT.dll` は、既定では従来通り、地上波・BS/CS のみが受信対象として設定されています。  
ケーブルテレビを受信するには、`BonDriver_PX-MLT.ini` → `[BonDriver]` → `System` に `ISDB-C` を、  
スカパー！プレミアムサービス光を受信するには `J.83B` を明示的に追加してください (例: `System="ISDB-T,ISDB-S,ISDB-C"`)。

```ini
[BonDriver]
Name="PX-MLT"
; ケーブルテレビ (ISDB-C) を受信する際は 2つ目、スカパー！プレミアムサービス光 (J.83B) を受信する際は
; 3つ目の System の行の先頭の ; を外し、1つ目の行の先頭に ; を付ける
System="ISDB-T,ISDB-S"
;System="ISDB-T,ISDB-S,ISDB-C"
;System="ISDB-T,ISDB-S,J.83B"
...
```

> [!TIP]  
> EDCB (EpgDataCap_Bon) などの「全チューニング空間の全チャンネルを順に選局して一括でチャンネルスキャンを行う」受信ソフトウェアでは、実際には全て受信できないチューニング空間であっても、チャンネルスキャン時に毎回選局されます。  
> ケーブルテレビのチャンネル定義は約450行、スカパー！プレミアムサービス光は約110行あり、受信できない環境では1チャンネルごとに受信を待ってから次へ進む形となるため、既定でこれらのチューニング空間を有効にすると、チャンネルスキャンに非常に時間が掛かります。  
> こうした理由により、アンテナで地上波と BS/CS だけを受信している大半のユーザーのチャンネルスキャンまで遅くなってしまうことから、ISDB-C / J.83B は既定では無効化されています。

> [!NOTE]  
> ケーブルテレビでは、1つの物理チャンネルで複数の放送をまとめて送出していることがあります (TSMF 方式)。  
> チャンネル定義にある「C52Ch/TS1」のような行は、こうした TSMF 方式で送出されているチャンネルの、2本目以降の TS を受信するためのものです。  
> 当該物理チャンネルに該当する TS がなければ、チャンネルスキャン時に自動的に除外されます。

> [!NOTE]  
> BS4K が再送信されているケーブルテレビにおいて 4K 放送を受信するには、別途 [BonDriver_dantto4k](https://github.com/nekohkr/dantto4k) と組み合わせてご利用ください。

### Linux

[recisdb](https://github.com/kazuki0824/recisdb-rs) を使い、次のようにチャンネルを指定して ISDB-C / J.83B を受信できます。  

- `ISDBC-C52` (ケーブルテレビ: C52)、`ISDBC-20` (ケーブルテレビ: UHF 20ch)
- `ISDBC-C52_1` (ケーブルテレビ: C52 の2本目の TS (TSMF))
- `J83B-H001` 〜 `J83B-H105`、`J83B-374950` (スカパー！プレミアムサービス光: 番号か中心周波数 (kHz) で指定)

受信ソフトウェアを開発する方向けの ioctl 仕様は、[ISDB-C と J.83 Annex B の選局の仕様](isdbc_tuning.md) に記載されています。

### macOS

`px4rec` の `C` でケーブルテレビ (ISDB-C)、`J` で J.83 Annex B を選局できます。ISDB-C の TSMF で多重された2本目以降の TS は `--tsmf` で指定します。J.83B の既定周波数は H001=93.25 MHz から6.5 MHz刻みで求め、地域別の周波数ずれは `--freq-khz` で直接指定します。指定方法は [録画 (px4rec)](install_macos.md#6-録画-px4rec) を参照してください。J.83B の実機受信は未確認です。

### MyGica T230C

MyGica T230C は ISDB-C と J.83 Annex B を選局できます (実験的)。チャンネル定義の形式は PX-MLT 系と同じで、Windows では `BonDriver_T230C` を使います。Si2168 の公開ドライバに ISDB-C (J.83 Annex C) の設定がないため、ISDB-C は DVB-C 6 MHz の設定で受信しています。J.83 Annex B は Si2168-D60 の仕様書の記載と TBS の公開ドライバーの設定値に基づき、実機の J.83B 信号では未確認です。対象は日本のスカパー！プレミアムサービス光で、シンボルレートは 5.6 Msym/s に固定しています (米国のケーブルの 5.06 / 5.36 Msym/s は対象外)。詳細は [T230C の説明](t230c.md) を参照してください。

MyGica T230A (USB `0572:689a`) は、T230C2 と同じ経路で ISDB-C を受信でき、J.83 Annex B も選局できます (実験的。J.83B は実機の信号では未確認)。Windows では `T230A.inf` を割り当て、`BonDriver_T230C` と `DriverHost_PX4.ini` の T230A の定義を使います。Si2168 と Si2141 のファームウェアの配置は T230C と同じで、[T230C / T230A の別紙](t230c.md) に従ってください。実機確認は Linux のみで、Windows と macOS は未確認です。確認の範囲は別紙に記載しています。

> [!WARNING]  
> 2026/10/29 現在、recisdb の ISDB-C / J.83B サポートは [kazuki0824/recisdb-rs#202](https://github.com/kazuki0824/recisdb-rs/pull/202) にて開発中です。  
> recisdb の新バージョンがリリースされるまでは、こちらのブランチを自ビルドした上でご利用ください。

## LNB電源の出力

### PLEX PX-W3U4/Q3U4/W3PE4/Q3PE4

出力なしと 15V の出力のみに対応しています。デフォルトでは LNB 電源の出力を行いません。  
LNB 電源の出力を行うには、recpt1 を実行する際のパラメータに `--lnb 15` を追加してください。

Windows では、BonDriver_PX4-S.ini に記載の `LNBPower=0` を `LNBPower=1` に変更してください。

### PLEX PX-W3PE5/Q3PE5

出力なしと 15V の出力のみに対応しているものと思われます。

### PLEX PX-MLT5PE/MLT8PE

対応していないものとされていましたが、5ch の有志により、正しく LNB 電源を出力できることが確認されています ([参考](https://mevius.5ch.net/test/read.cgi/avi/1648542476/267-288))。

### PLEX PX-M1UR / e-Better DTV02-1T1S-U/DTV02A-1T1S-U

対応しておりません。

### e-Better DTV02A-4TS-P

対応していると思われます。

### e-Better DTV02A-5TS-P

ハードウェア上 PX-MLT5PE と同一機種であることから、LNB 電源の動作も PX-MLT5PE と共通です。

## 備考

### 内蔵カードリーダーやリモコンについて

WinUSB 版、macOS 版、Linux 版で対応デバイスの内蔵カードリーダーを PC/SC リーダーとして利用できます。Windows はアプリケーションローカルの `WinSCard.dll`、macOS / Linux は [IFD ハンドラー](../pcsc/README.md)を使います。リモコンの操作には対応していません。

### e-Better DTV02-1T1S-U について

e-Better DTV02-1T1S-U は、個体によりデバイスからの応答が無くなることのある不具合が各所にて多数報告されています。そのため、このドライバでは「実験的な対応」とさせていただいております。  
上記の不具合はこの非公式ドライバでも完全には解消できないと思われますので、その点は予めご了承ください。

### e-Better DTV02A-1T1S-U について

e-Better DTV02A-1T1S-U は、DTV02-1T1S-U に存在した上記の不具合がハードウェアレベルで修正されています。そのため、このドライバでは「正式な対応」とさせていただいております。


## 診断ログ

WinUSB / macOS の DriverHost_PX4 は `LogLevel` (`error`, `warn`, `info`, `debug`, `trace`)、`LogCategories` (`usb`, `i2c`, `demod`, `tuner`, `ts`, `card`, `auth`, `server`, `device`)、`LogFormat` (`text`, `jsonl`) を設定できます。TS 統計は `LogStatsInterval` を秒数で指定すると有効になり、USB 転送履歴は `LogUsbHistory=true` または `LogLevel=trace` で保持し、転送失敗時に直近の履歴を出力します。

```ini
[DriverHost_PX4]
LogLevel=debug
LogCategories=usb,i2c,demod,tuner,ts,card,auth,server,device
LogFormat=jsonl
LogStatsInterval=10
LogUsbHistory=true
```

Windows では DriverHost_PX4 のログをデバッガー出力 (`OutputDebugString`) へ出力するため、DebugView などで記録します。macOS では DriverHost_PX4 の標準エラーへ出力します。Linux 版はカーネルの `dev_err` / `dev_warn` / `dev_info` / dynamic debug を使います。周期統計は既定で無効です。ログ整形と出力は呼び出し元スレッドで同期実行されるため、受信品質を測るときはログ有効状態も記録してください。

USB 履歴には各転送の先頭 16 byte が含まれる場合があります。カード通信やサービス情報を含む可能性があるため、共有前に payload を確認・マスクしてください。統計出力は既定で無効です。受信中に USB payload の trace を有効にした測定は、出力負荷を含む条件として記録してください。

### 選局から最初の TS までの時間

DriverHost_PX4 の `Tune timing` 行には、周波数設定完了 (`set_ms`)、ロック確認 (`lock_ms`)、最初の TS packet (`first_ts_ms`) の経過時間が入ります。ログを複数回分まとめるときは次のツールで system / 周波数ごとの件数、中央値、p95、最大値を集計できます。p95 は nearest-rank 方式です。

```sh
python3 tools/tune_latency.py DriverHost_PX4.log
python3 tools/tune_latency.py --json DriverHost_PX4.log
```

このツールは保存済みログだけを読み、チューナーへの接続や選局は行いません。最適化前後を比べる際は、同じ機種・周波数・信号経路・受信負荷で記録したログを使ってください。

`BonDriver_PX4::GetSignalLevel()` は既存互換のため C/N を dB 単位で返します。校正済み RF 入力電力 (dBm) として解釈しないでください。C/N 換算は WinUSB / macOS のホスト受信機で共通 C 関数を使います。Linux の `PTX_GET_CNR` は PT1/PT3 互換の値を返す既存の ioctl で、全機種共通の統計 API とは異なります。CXD2856ER ISDB-C では valid BER を記録します。PER の分母が確定していない機種は raw count のまま記録し、他チップの BER / PER と統計 API への接続は未完了です。
