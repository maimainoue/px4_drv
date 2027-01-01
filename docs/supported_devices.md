# 対応機種

対応機種ごとの実装状況、未完了条件、製品の一覧、機種別の資料です。概要は [README に戻る](../README.md) を参照してください。

## 対応状況

次表の `○` はドライバ経路が実装済み、`△` は実装または実機確認に未完了条件がある状態、`—` と `×` は、その OS の実装 (Linux はカーネルドライバ) がない状態です。`×` の機種でも、macOS 版と同じ DriverHost_PX4 を Linux の libusb でビルドすると動くものがあり、その場合は未完了条件の欄に書いています。INI に製品名があるだけでは受信経路の実装と判定しません。「内蔵カード」の `○` は、内蔵の B-CAS カードリーダーを PC/SC リーダーとして使えること (ドライバの機種定義による。実機で確認した範囲は各別紙)、`—` は内蔵カードリーダーを持たないことです。「方式」の ISDB-C / J.83B は、既定では無効の機種があります (設定は [受信方法](usage.md))。

| 機種群 | 方式 | 内蔵カード | Linux | Windows (WinUSB) | macOS | 未完了条件 |
|---|---|:---:|:---:|:---:|:---:|---|
| PLEX PX4 系 | ISDB-T / ISDB-S | ○ (PX-Q3U4 / PX-Q3PE4 / PX-Q3PE5 は 2 デバイスのうち主デバイスの 1 個) | ○ | ○ | ○ | 製品ごとの機能差は各設定を参照 |
| PLEX PX-MLT 系 / DTV02A-4TS-P / DTV02A-5TS-P | ISDB-T / ISDB-S、設定で ISDB-C / J.83B | ○ (PX-MLT8PE の 3 チューナー側は なし) | ○ | ○ | ○ | ISDB-C / J.83B は [ケーブルテレビ (ISDB-C) / スカパー！プレミアムサービス光 (J.83B) の受信](usage.md#ケーブルテレビ-isdb-c--スカパープレミアムサービス光-j83b-の受信) を参照 |
| ISDB2056 / ISDBT2071 | ISDB-T / ISDB-S (PX-S1UR と ISDBT2071 は ISDB-T のみ) | ○ (定義上) | ○ | ○ | ○ | 製品・ロットごとの検証範囲は別紙を参照 |
| MyGica T230C 系 (USB `0572:c68a` は Linux の ID 表で T230C2) | ISDB-C / J.83B (実験的) | — | △ | △ | △ | ISDB-C と J.83B (実験的)。ISDB-C の実機確認は Windows のみ。J.83B は実機信号で未確認 |
| MyGica T230A (USB `0572:689a`) | ISDB-C / J.83B (実験的) | — | △ | △ | △ | ISDB-C と J.83B (実験的。T230C2 と同じ USB ブリッジ、Si2168、Si2141 を共有し、GPIO の手順だけが異なる)。ISDB-C の実機確認は Linux 6.12 のみ。J.83B は実装と自動試験のみで、実機信号で未確認。Windows と macOS は INF と設定を追加しただけで実機未確認。詳細は [T230C / T230A の別紙](t230c.md) |
| Astrometa T2hybrid (USB `15f4:0135`) | ISDB-C (実験的) | — | △ | △ | △ | ISDB-C のみ (実験的)。Linux のカーネルは 30 分受信まで、Linux のユーザー空間 (libusb のホスト) は 12 回の短時間受信 (連続性エラー 0) まで実機確認 (仮想マシン上)。macOS は同じソースでビルドと自動試験 (Intel Mac) まで確認、実機の受信は未確認。Windows は WinUSB の転送と INF を実装済み (仮想マシン上の x64 で、10 分の受信と停止、再接続まで確認。実機へ直接つないだ環境は未確認)。標準の `cx231xx` との共存手順は [別紙](devices/t2hybrid.md) |
| Siano RIO (PX-S1UD V2.0 / PX-Q1UD 系) | ISDB-T (実験的) | — | △ | △ | △ | ISDB-T のみ (実験的)。実機確認は Windows と、Linux 6.12 の PX-S1UD V2.0 (ISDB-T を 30 秒受信) まで。PX-Q1UD の1機能に未解決の受信差がある。詳細は [Siano の別紙](siano_tuners.md) |
| PIXELA PIX-DT181-PU0 (`06b8:102b`) | ISDB-T | △ | △ | △ | △ | ユーザーランドホストのみ (カーネルドライバなし)。ISDB-T 1 基と内蔵カード。ファームウェアは fwtool で公式アプリから抽出して用意する。実機確認は Linux のユーザーランドホストまで: 30 分の録画 (17,238,217 パケット、sync/TEI/連続性エラー 0)、チャンネル切り替え、カードリレー (カード情報・INT、録画中の ECM リレー)、raw / raw_fix (オフライン照合で不一致 0)。BS/CS は未対応。`pcscd` 経由の経路は未接続。Windows は MSVC のクリーンビルドが未確認、macOS はビルド・実機とも未確認。詳細は [DT181 の別紙](devices/dt181.md) |
| PIXELA PIX-DT195 (`06b8:103a`) | ISDB-T | △ | △ | △ | △ | DT295 と同じ経路 (MB86 共通層) で ISDB-T 1基と内蔵カードを扱う (実験的)。カーネルドライバとユーザーランドホストの両方が対象で、ユーザーランドホストは機種定義を追加し、Linux のユーザーランドホストで受信 15 秒 (298,751 パケット、TEI 0、飛び 0)、カードの往復 30 回 (失敗 0)、受信中の同時実行を確認した。Windows と macOS のホストは実機未確認。B-CAS カード 1 枚で、ATR と T=1 の往復を、単独と 27ch の同時受信で各 60 秒 (失敗 0) 確認した。`pcscd` 経由の APDU (B-CAS の初期設定条件コマンド) は、2 台の同時でも失敗 0。`pcscd` 経由で、27ch の 60 秒の録画のスクランブル (632,918 パケット) を、カードの ECM の復号で 0 にできた。B-CAS 以外のカード、長時間、視聴は未確認。実機確認は Linux のホスト直結、QEMU パススルー、USB/IP (WSL2) の 3 経路の 1 台まで。ホスト直結では UHF 23、26、27ch で連続性エラー 0 (27ch は 10 分)、チャンネル切り替え 450 周期で異常 0 (カード往復との同時の 300 周期を含む)、USB/IP では連続性エラーが出た。詳細は [DT295 の別紙](devices/dt295.md#pix-dt195-実験的)。Linux のカーネル実装は MB86 共通層 (boot0 直接方式) へ差し替え済みで、差し替え後は 27ch の受信 15 秒 (298,746 パケット、TEI 0、飛び 0) とカードの往復 15 回 (失敗 0) を確認した。それ以前の Linux の記録は差し替え前の実装での結果 |
| Sony CECH-ZD1 J (`054c:04b2`) | ISDB-T | ○ | △ | △ | △ | ISDB-T 1基。macOS で30分受信、カード、復号を確認済み。Linux (6.1、6.8、6.12) で、受信 (10 分の同時受信)、カード (B-CAS の往復と、`pcscd` 経由の APDU)、unbind と `rmmod` の反復を確認済み。Windows の実機は未確認。Linux は `/dev/tornevideo*`。詳細は [torne の別紙](devices/torne.md)。Linux のカーネル実装は MB86 共通層 (boot0 直接方式) へ差し替え済みで、差し替え後は受信 10 秒と 30 秒 (TEI 0、飛び 0) とカードの往復 25 回 (失敗 0) を確認した。それ以前の Linux の記録は差し替え前の実装での結果。ユーザーランドホストも MB86 共通層へ差し替え済みで、受信中のカード接続も確認済み |
| PIXELA PIX-DT295 (`06b8:103b` / `06b8:105c`) | ISDB-T | ○ | △ | △ | △ | ISDB-T 1基と内蔵カード (実験的)。実機確認は Linux 6.12、Windows 11 (2 台の同時受信とカード)、macOS 11 の Intel Mac (2 台の同時受信と B-CAS の復号) まで。macOS では、スリープからの復帰後に選局に失敗し、`DriverHost_PX4` の再起動が必要になる。BS/CS (ISDB-S) は未実装。詳細は [DT295 の別紙](devices/dt295.md)。Linux のカーネル実装は MB86 共通層 (boot0 直接方式) へ差し替え済みで、差し替え後は Rev.01 で受信 10 秒と 30 秒 (TEI 0、飛び 0) とカードの往復 25 回、Rev.02 で受信 15 秒とカードの往復 15 回 (どちらも失敗 0) を確認した。それ以前の Linux の記録は差し替え前の実装での結果。ユーザーランドホストも MB86 共通層へ差し替え済みで、差し替え後は Linux のユーザーランドホストで Rev.02 と PIX-DT195 の受信とカード、同時実行を確認した。Rev.01 のホストでの確認と、Windows、macOS での差し替え後の確認はまだ |
| BUFFALO DT-H11/U2 (`0411:01da`) <br> BUFFALO DT-H71/U2 (`0411:01ff`、ISDB-T 側だけ) | ISDB-T | — | — | △ | △ | 実験的。ISDB-T 1基。device モードは、純正の `CoBDACom.dll` を利用者が用意する (内蔵カードは未対応)。DT-H71/U2 は raw モード (`Dth11StreamMode="raw"`) も選べるが、実機は Linux のユーザー空間のホストの 1 台だけで、Windows と macOS、長時間、失敗時の動作は未確認。詳細は [DT-H11/U2 の別紙](devices/dth11.md) と [DT-H71/U2 の別紙](devices/dth71.md) |
| I-O DATA GV-MVP/XZ (`04bb:0530`。実機確認は XZ2 の 1 台と、macOS での XZ の 1 台) | ISDB-T | ○ | △ | △ | △ | ISDB-T 1基と内蔵カード (実験的)。実機確認は Linux 6.12、Windows 11 (10 分の受信とカード)、macOS 11 の Intel Mac (11 分の受信と B-CAS の復号、抜去) まで。BS/CS (ISDB-S) は未実装。差し替え後のホストは、macOS の GV-MVP/XZ で、カードを使いながらの受信 10 分 (TEI 0、飛び 0、APDU の失敗 0) を確認した。Linux と Windows での XZ、および XZ3 の機材は未確認。詳細は [XZ の別紙](devices/xz.md)。Linux のカーネル実装は MB86 共通層 (boot0 直接方式) へ差し替え済みで、差し替え後は XZ2 で受信 10 秒と 30 秒 (TEI 0、飛び 0) とカードの往復 25 回 (失敗 0) を確認した。それ以前の Linux の記録は差し替え前の実装での結果。ユーザーランドホストも MB86 共通層へ差し替え済みで、差し替え後は Linux のユーザーランドホストで XZ2 の受信とカード、同時実行を確認した |
| TurboSight TBS 5530 (`734c:5530`) | ISDB-T / ISDB-C (実験的) | — | △ | △ | △ | ISDB-T 1基 (実験的)。ISDB-C (CATV。J.83 Annex C、64QAM) も受信でき、Linux と macOS の実機で確認済み。Windows は実装のみで未確認 (Windows と macOS は `ExperimentalISDBC` で有効にする)。BS/CS (ISDB-S) は衛星側の M88RS6060 が DVB-S/S2 専用のため受信できない。ファームウェア `dvb-usb-id5530.fw` は利用者が用意する (毎回の接続で送る)。実機確認は Linux 6.12 (仮想マシンへのパススルーと実機のホスト)、macOS 11 の Intel Mac (DriverHost_PX4 で 60 秒の受信)、Windows 11 (BonDriver 経由の受信、10 分) まで。連続性エラーが出る (仮想マシンのパススルー経由は 10 秒あたり数十回。実機のホストでは、この環境で 5 秒に 1,700 回ほどの飛び) が、原因は未確認。カードリーダーを持たないため B-CAS は対象外。詳細は [TBS 5530 の別紙](devices/tbs5530.md) |
| I-O DATA GV-MVP/HZ2W (`04bb:0526`、起動前は `1738:5211`) | ISDB-T 2 系統 | ○ | △ | △ | △ | **ISDB-T 2 系統と内蔵 B-CAS カード** (実験的)。地上波の受信は、ユーザー空間のホスト (Windows の WinUSB、libusb でビルドした DriverHost_PX4) と、Linux のカーネルモジュールの両方が対象。Linux のカーネルモジュールは、`/dev/hz2wvideo0` と `/dev/hz2wvideo1` (ISDB-T) と `/dev/px4card/*` を公開する。カーネルモジュールは firmware 送信後の機器だけを扱う。カーネルモジュールの受信の実機確認は、[HZ2W の別紙](devices/hz2w.md)の「Linux のカーネルモジュールでの受信」を参照。カードだけの時点 (過去の記録) では、usbip 経由で、10 分のカード往復 (1198 回、失敗 0)、取り外し、再接続、`rmmod` まで。B-CAS 初期化命令を、Linux (libusb) 版のホストで 1000 回、Windows 版 (cold からの起動を含む) で 8 回、Windows の WinSCard 経由で 71 回、すべて成功。録画した TS の復号も確認 (先頭 40 MB)。macOS は、ビルドと自動試験だけで、実機は未確認。firmware は利用者が [fwtool](../fwtool/) で取り出して置く。詳細は [HZ2W の別紙](devices/hz2w.md) |
| I-O DATA GV-MACTV (`04bb:0523`、起動前は `1738:5211`) | ISDB-T | ○ | △ | △ | △ | **ISDB-T 1 基と内蔵 B-CAS カード** (実験的)。対象は Linux のカーネルモジュール (`/dev/mactvvideo0` と `/dev/px4card/*`) と、ユーザーランドのホスト (DriverHost_PX4)。カーネルモジュールは firmware 送信後の機器だけを扱い、firmware は利用者が [fwtool](../fwtool/) で取り出してユーザーランドから送る。ホストは cold への firmware 送信も共通の定義 (Type=ASV5211) で行う。実機確認は、カーネルモジュールで受信 (UHF 27ch の 15 秒で TEI 0、連続性の飛び 0、同期外れ 0) とカード (ATR 一致、往復 13 回で失敗 0)、Linux のユーザーランドホストで cold からの起動、27ch と 16ch の受信 (各 15 秒、エラー 0) と B-CAS の復号 (27ch の 20 秒でスクランブル 0) まで。Windows と macOS は INF と設定を追加しただけで実機未確認で、Windows は px4_drv_winusb.cat の再生成が別途必要。詳細は [GV-MACTV の別紙](devices/mactv.md) |
| I-O DATA GV-MVP/FZ 系 (GV-MVP/FZ `04bb:0533` / GV-MVP/FZ/WH `04bb:0539` / GV-MVP/FZ-LO `04bb:053e` / GV-DTX051 `04bb:053d`) | ISDB-T | △ | △ | △ | △ | ISDB-T 1 基と内蔵カード。受信経路は、ユーザーランドホストと Linux のカーネルドライバの 2 つがあり、どちらも boot0 直接方式 (MB86 共通層) で、ファームウェアは使わない。内蔵カードは物理カードをそのまま提供する。カーネルドライバの実機確認は GV-MVP/FZ/WH と GV-DTX051 で、受信 10 秒と 30 秒 (TEI 0、飛び 0) とカードの往復 25 回 (失敗 0) まで。GV-MVP/FZ と GV-MVP/FZ-LO のカーネル経路は未確認。ユーザーランドホストの実機確認は GV-DTX051 で、受信、カードの往復 30 回 (失敗 0)、受信とカードの同時実行までと、macOS の GV-MVP/FZ で、カードを使いながらの受信 10 分 (TEI 0、飛び 0、APDU の失敗 0)。GV-MVP/FZ/WH と GV-MVP/FZ-LO でのホストの実機確認と、Windows は未確認。詳細は [FZ の別紙](devices/fz.md) |
| I-O DATA GV-M2TV (`04bb:053a`) | ISDB-T | △ | △ | △ | △ | ISDB-T 1 基と内蔵カード。Linux のカーネルドライバ (boot0 直接方式、MB86 共通層。GV-MVP/FZ 系と同じ記述子) で扱う。実機確認は受信 10 秒と 30 秒 (TEI 0、飛び 0。30 秒の初回だけ仮想マシンの競合時に一過性の飛びがあり、再試行では出なかった) とカードの往復 25 回 (失敗 0) まで。ユーザーランドホストの機種定義も追加したが、ホストでの実機確認はまだ。詳細は [FZ の別紙](devices/fz.md) |
| Quixun QRS-UT100B (`3275:7020`、起動前は `1738:5211`) | ISDB-T | ○ | △ | △ | △ | ISDB-T 1基と内蔵カード (実験的)。起動前の ID は HZ2W と同じで、firmware はユーザー空間のホスト (DriverHost_PX4) が送る。Linux のカーネルモジュールは、firmware 送信後の機器だけを扱う。実機確認は Linux のカーネルモジュールで 30 分の受信とカード、チャンネル切り替え、取り外し、libusb 版のホストで 30 分の受信とカード、Windows 10 (VM) で受信、WinSCard 経由のカード、チャンネル切り替え 40 回まで。Windows の 30 分では連続性エラーが出る回があり (37 件、21 件、検証 VM の Windows Update を止めた回は 0 件)、原因は VM の負荷が疑わしいが確定していない。macOS はビルドと自動試験だけ。地上波専用の機種のため、BS/CS (ISDB-S) は非対応。詳細は [UT100B の別紙](devices/ut100b.md) |

T230C 系、Siano RIO、CECH-ZD1 J は3 OS とも受信経路を持ちますが、上表の OS で実機確認が残っています。
PIX-DT295 と GV-MVP/XZ は、Linux、Windows、macOS (Intel Mac、macOS 11) の受信経路を実機で確認しています。確認範囲と未確認の条件は、[DT295 の別紙](devices/dt295.md) と [XZ の別紙](devices/xz.md) に記載しています。

## 対応デバイス

- PLEX

	- PX-W3U4
	- PX-Q3U4
	- PX-W3PE4
	- PX-Q3PE4
	- PX-W3PE5
	- PX-Q3PE5
	- PX-MLT5PE
	- PX-MLT8PE
    - PX-M1UR
    - PX-S1UR
    - PX-S1UD V2.0 / PX-Q1UD (実験的)

- MyGica

	- T230C 系 (USB `0572:c68a` の個体は T230C2、ISDB-C / J.83B・実験的)
	- T230A (USB `0572:689a`、ISDB-C / J.83B・実験的。J.83B は実機未確認)

- BUFFALO

	- DT-H11/U2 (`0411:01da`。ISDB-T のみ・実験的。詳細は [dth11.md](devices/dth11.md))
	- DT-H71/U2 (`0411:01ff`。ISDB-T のみ・実験的。詳細は [dth71.md](devices/dth71.md))

- Sony

	- CECH-ZD1 J (ISDB-T のみ・実験的)

- PIXELA

	- PIX-DT181-PU0 (`06b8:102b`。ISDB-T のみ・ユーザーランドホストのみ。Linux で実機確認済み。詳細は [DT181 の別紙](devices/dt181.md))
	- PIX-DT195 (`06b8:103a`。ISDB-T のみ・実験的。詳細は [DT295 の別紙](devices/dt295.md#pix-dt195-実験的))
	- PIX-DT295 (Rev.01 `06b8:103b` / Rev.02 `06b8:105c`。ISDB-T と内蔵カードのみ・実験的。Linux、Windows、macOS (Intel Mac) で確認済み。詳細は [DT295 の別紙](devices/dt295.md))

- I-O DATA

	- GV-MVP/XZ (ISDB-T と内蔵カードのみ・実験的。Linux、Windows、macOS (Intel Mac) で確認済み。実機確認は GV-MVP/XZ2 の 1 台と、macOS での GV-MVP/XZ の 1 台。詳細は [XZ の別紙](devices/xz.md))
	- GV-MVP/FZ (`04bb:0533`) / GV-MVP/FZ/WH (`04bb:0539`) / GV-MVP/FZ-LO (`04bb:053e`) / GV-DTX051 (`04bb:053d`) (ISDB-T のみ・実験的。ユーザーランドホストと Linux のカーネルドライバ (boot0 直接方式) で扱う。詳細は [FZ の別紙](devices/fz.md))
	- GV-M2TV (`04bb:053a`) (ISDB-T のみ・実験的。カーネルドライバとユーザーランドホストで扱う。ホストは実機未確認。詳細は [FZ の別紙](devices/fz.md))
	- GV-MACTV (`04bb:0523`) (ISDB-T のみ・実験的。カーネルドライバとユーザーランドホストで扱う。ホストの実機確認は Linux のみ。詳細は [GV-MACTV の別紙](devices/mactv.md))

- TurboSight

	- TBS 5530 (ISDB-T、ISDB-C・実験的。ファームウェア `dvb-usb-id5530.fw` は利用者が用意。Linux、Windows、macOS (Intel Mac) で受信を確認済み。詳細は [TBS 5530 の別紙](devices/tbs5530.md))

- Quixun

	- QRS-UT100B (ISDB-T と内蔵カードのみ・実験的。詳細は [UT100B の別紙](devices/ut100b.md))

- e-Better

	- DTV02-1T1S-U (実験的)
	- DTV02A-1T1S-U
	  - チップ構成が一部変更された、ロット番号 2309 (2023年9月) 以降の DTV02A-1T1S-U にも対応しています。  
	  手元の実機では問題なく動作していますが、長期間の動作テストは行えていないため、未知の不具合があるかもしれません。
	- DTV02A-4TS-P
	- DTV02A-5TS-P (PX-MLT5PE のリブランド品)
	- DTV03A-1TU (実験的)
	  - チップ構成が大幅に変更された、ロット番号 2021-11 以降の個体のみ対応しています。

> [!NOTE]  
> 2021 年以降メンテナンスされていない [nns779/px4_drv](https://github.com/nns779/px4_drv) から、新規に下記チューナーのサポートを追加しています。
> 
> - PLEX PX-M1UR
> - PLEX PX-S1UR
> - PLEX PX-S1UD V2.0 / PX-Q1UD (Siano RIO、実験的)
> - e-Better DTV02A-5TS-P (PX-MLT5PE のリブランド品)
> - e-Better DTV02A-1T1S-U / Digibest ISDB2056 (Windows 版ドライバを新規追加)
> - e-Better DTV02A-1T1S-U (ロット番号 2309 以降) / Digibest ISDB2056N
> - e-Better DTV03A-1TU / Digibest ISDBT2071 (ロット番号 2021-11 以降)

> [!WARNING]  
> PX-M1UR または DTV02(A)-1T1S-U で CATV（周波数変換パススルー）の ISDB-T C13ch ~ C24ch を受信するには、[専用の recpt1 フォーク (hendecarows/recpt1)](https://github.com/hendecarows/recpt1) が必要となります。  
> [stz2012/recpt1](https://github.com/stz2012/recpt1) や [recisdb](https://github.com/kazuki0824/recisdb-rs) では、当該機種にて C13ch ~ C62ch を正常に選局できないことが報告されています（[詳細はこちら](https://github.com/tsukumijima/px4_drv/issues/16)）。  
> ただし、C13ch ~ C24ch 以外のチャンネルであれば、stz2012/recpt1 や recisdb でも問題なく選局・受信が可能です。

PX-S1UD V2.0 / PX-Q1UD は Siano RIO 系の別プロトコルです。Windows/macOS DriverHost と Linux px4_drv の `/dev/sianovideo*` 経路、ファームウェア、検証状況は [Siano チューナーの説明](siano_tuners.md)を参照してください。Linux 標準 `smsusb` ドライバーも同じ USB ID を扱うため、同じ USB function はどちらか一方のドライバーへ割り当てます。

## 機種別資料

- [ISDB-C と J.83 Annex B の選局の仕様](isdbc_tuning.md)
- [T230C / T230C2 の Linux 参照手順と方式の制限](t230c_linux_reference.md)
- [Siano RIO と対応チューナー](siano_tuners.md)
- [Sony CECH-ZD1 J (torne)](devices/torne.md)
- [PIXELA PIX-DT295](devices/dt295.md)
- [BUFFALO DT-H11/U2](devices/dth11.md)
- [BUFFALO DT-H71/U2](devices/dth71.md)
- [I-O DATA GV-MVP/XZ](devices/xz.md)
- [TurboSight TBS 5530](devices/tbs5530.md)
- [I-O DATA GV-MVP/HZ2W (ISDB-T 2 系統と内蔵カード)](devices/hz2w.md)
- [I-O DATA GV-MACTV (ISDB-T と内蔵カード)](devices/mactv.md)
- [確認用ツール (Linux のカーネルモジュール用。受信の質の集計、内蔵カードリーダーの試験)](tools.md)

設計記録、検証記録、カードリーダーの実装経緯を含む全文書の一覧は [docs/README.md](README.md) にあります。
