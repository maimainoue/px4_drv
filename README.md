# px4_drv - Unofficial Linux / Win / mac driver for PLEX PX4/PX5/PX-MLT, torne, PIX-DT295, GV-MVP/XZ2, GV-MVP/FZ, TBS 5530 and more ISDB-T/S/C receivers

PLEX / e-Better / I-O DATA ほか から発売された各種 ISDB-T/S/C チューナー向けの 非公式 Linux chardev ドライバ / Windows (WinUSB) ドライバ / macOS/Linux 版 DriverHost_PX4 です。
PLEX 社の [Webサイト](http://plex-net.co.jp) にて配布されている公式ドライバとは**別物**です。

[nns779/px4_drv](https://github.com/nns779/px4_drv) -> [tsukumijima/px4_drv](https://github.com/tsukumijima/px4_drv) -> [stuayu/px4_drv](https://github.com/stuayu/px4_drv) の forkです。いろいろつめこんでいます。対応と記載があっても動かなくなっているかもです。

## 対応機種

`○` はドライバ経路が実装済み、`△` は実装または実機確認に未完了条件がある状態 (実験的を含む)、`—` は、その OS の実装がない状態です (OS の列の記号)。「内蔵カード」の列の `○` は、内蔵の B-CAS カードリーダーを PC/SC リーダーとして使えること (ドライバの機種定義による。実機で確認した範囲は各別紙)、`—` は内蔵カードリーダーを持たないこと、`※` は、製品に実物のスロットがあるかを確認しておらず、ドライバの定義が持つとしていることです。「方式」は、このドライバで受信できる方式です。ハードウェアが対応していても、DVB など国内の放送で使わない方式は省略しています。ISDB-C / J.83B は、既定では無効の機種があります (設定は [受信方法](docs/usage.md))。製品の一覧、機種ごとの未完了条件、実機確認の範囲、機種別の資料は [対応機種](docs/supported_devices.md) を参照してください。

| 機種 | 方式 | チューナー数 | 内蔵カード | Linux | Windows (WinUSB) | macOS |
|---|---|---|---|:---:|:---:|:---:|
| PLEX PX-W3U4 / PX-Q3U4 <br> PLEX PX-W3PE4 / PX-Q3PE4 <br> PLEX PX-W3PE5 / PX-Q3PE5 | ISDB-T / ISDB-S | PX-W3 系: T 2 + S 2 <br> PX-Q3 系: T 4 + S 4<br>(2 デバイスで 8) | ○  | ○ | ○ | ○ |
| PLEX PX-MLT5PE / PX-MLT8PE <br> e-Better DTV02A-4TS-P (Digibest ISDB6014) <br> e-Better DTV02A-5TS-P | ISDB-T / ISDB-S、<br>設定で ISDB-C / J.83B | 4 or 5 or 8<br>(T/S 共用) <br> (PX-MLT8PE は<br>5 + 3 の 2 デバイス) | ○ | ○ | ○ | ○ |
| PLEX PX-M1UR / PX-S1UR <br> e-Better DTV02-1T1S-U / DTV02A-1T1S-U <br> Digibest ISDB2056 / ISDB2056N | ISDB-T / ISDB-S <br> (PX-S1UR は ISDB-T のみ) | 1 (T/S 共用) <br> (PX-S1UR は T のみ) | ○※ | ○ | ○ | ○ |
| e-Better DTV03A-1TU ロット番号 2021-11 以降 <br> Digibest ISDBT2071 | ISDB-T | 1 | ○※ | ○ | ○ | ○ |
| PLEX PX-S1UD V2.0 / PX-Q1UD <br> VASTDTV VT20 | ISDB-T | 1 | — | △ | △ | △ |
| MyGica T230A (`0572:689a`) <br> MyGica T230C (`0572:c68a` T230C2) | ISDB-C / J.83B | 1 (C / J.83B 共用) | — | △ | △ | △ |
| Sony CECH-ZD1 J (`054c:04b2`) | ISDB-T | 1 | ○ | △ | △ | △ |
| PIXELA PIX-DT181-PU0 (`06b8:102b`) | ISDB-T <br> (ISDB-S未実装) | 1 | △ | △ | △ | △ |
| PIXELA PIX-DT195 (`06b8:103a`) <br> PIXELA PIX-DT295 <br> (Rev.01`06b8:103b` / Rev.02`06b8:105c`) | ISDB-T <br> (ISDB-S未実装) | 1 (T/S 共用) | ○ | △ | △ | △ |
| I-O DATA GV-MVP/XZ / XZ2 / XZ3 <br> (`04bb:0530`) | ISDB-T <br> (ISDB-S未実装) | 1 (T/S 共用) | ○ | △ | △ | △ |
| I-O DATA GV-MVP/HZ2W <br> (`04bb:0526`、起動前:`1738:5211`) | ISDB-T | 2 | ○ | △ | △ | △ |
| I-O DATA GV-MACTV <br> (`04bb:0523`、起動前:`1738:5211`) | ISDB-T | 1 | ○ | △ | △ | △ |
| I-O DATA GV-MVP/FZ (`04bb:0533`) <br> I-O DATA GV-MVP/FZ/WH (`04bb:0539`) <br> I-O DATA GV-MVP/FZ-LO (`04bb:053e`) <br> I-O DATA GV-M2TV (`04bb:053a`) <br> I-O DATA GV-DTX051 (`04bb:053d`) | ISDB-T | 1 | △ | △ | △ | △ |
| Quixun QRS-UT100B <br> (`3275:7020`、起動前:`1738:5211`) | ISDB-T | 1 | ○ | △ | △ | △ |
| TurboSight TBS 5530 (`734c:5530`) | ISDB-T / ISDB-C <br> (J.83B は未実装、BS/CS は非対応) | 1 (T / C 共用) | — | △ | △ | △ |
| Astrometa T2hybrid (`15f4:0135`) | ISDB-C <br> (ISDB-T は未実装) | 1 | — | △ | △ | △ |
| BUFFALO DT-H11/U2 (`0411:01da`) <br> BUFFALO DT-H71/U2 (`0411:01ff`) | ISDB-T <br> (DT-H71/U2 の ISDB-S は未実装) | 1 | — | — | △ | △ |

### Linux のデバイスファイル

Linux のカーネルドライバは、チューナーごとに chardev を作ります。内蔵カードリーダーを持つ機種は、受信機のほかに `/dev/px4card/*` も作ります (使い方は [Linux のインストール手順](docs/install_linux.md#32-デバイスファイルの確認))。

| 機種 | デバイスファイル |
|---|---|
| PX-W3U4 / PX-W3PE4 / PX-W3PE5 | `/dev/px4video0` 〜 `3` (S, S, T, T の順) |
| PX-Q3U4 / PX-Q3PE4 / PX-Q3PE5 | `/dev/px4video0` 〜 `7` (S, S, T, T が 2 組) |
| PX-S1UD V2.0 | `/dev/sianovideo0` |
| PX-Q1UD | `/dev/sianovideo0` 〜 `3` (USB function ごとに 1 つ) |
| MyGica T230A / T230C | `/dev/px4video0` |
| PX-MLT5PE / DTV02A-5TS-P | `/dev/pxmlt5video0` 〜 `4` |
| PX-MLT8PE | `/dev/pxmlt8video0` 〜 `7` |
| DTV02A-4TS-P | `/dev/isdb6014video0` 〜 `3` |
| DTV02-1T1S-U / DTV02A-1T1S-U (ロット番号 2309 以降を含む) | `/dev/isdb2056video0` |
| DTV03A-1TU | `/dev/isdbt2071video0` |
| PX-M1UR | `/dev/pxm1urvideo0` |
| PX-S1UR | `/dev/pxs1urvideo0` |
| Sony CECH-ZD1 J | `/dev/tornevideo0` |
| PIXELA PIX-DT195 / PIX-DT295 | `/dev/dt295video0` |
| I-O DATA GV-MVP/XZ / XZ2 / XZ3 | `/dev/xzvideo0` |
| I-O DATA GV-MVP/FZ / GV-MVP/FZ/WH / GV-MVP/FZ-LO / GV-M2TV / GV-DTX051 | `/dev/fzvideo0` |
| I-O DATA GV-MVP/HZ2W | `/dev/hz2wvideo0` 〜 `1` |
| I-O DATA GV-MACTV | `/dev/mactvvideo0` |
| Quixun QRS-UT100B | `/dev/ut100bvideo0` |
| TurboSight TBS 5530 | `/dev/tbs5530video0` |
| Astrometa T2hybrid | `/dev/t2hybridvideo0` |

## インストール

| OS | 手順 | 概要 |
|---|---|---|
| Windows (WinUSB) | [インストールとアンインストール](docs/install_windows.md) | 自己署名証明書とドライバを導入し、BonDriver を DTV アプリケーションへ配置する。ビルド済みのアーカイブは [tsukumijima/DTV-Builds](https://github.com/tsukumijima/DTV-Builds) にある |
| Linux | [インストールとアンインストール](docs/install_linux.md) | Debian パッケージ (強く推奨) か DKMS でカーネルドライバを導入する。内蔵 B-CAS カードリーダーは pcscd 用ドライバ (`px4-drv-pcsc`) で使う |
| macOS | [インストールとアンインストール](docs/install_macos.md) | ソースからビルドした DriverHost_PX4 を launchd などで起動し、`px4rec` で録画する |

## 使い方と技術情報

- [受信方法](docs/usage.md#受信方法)、[ケーブルテレビ (ISDB-C) / スカパー！プレミアムサービス光 (J.83B) の受信](docs/usage.md#ケーブルテレビ-isdb-c--スカパープレミアムサービス光-j83b-の受信)、[LNB 電源の出力](docs/usage.md#lnb電源の出力)、[診断ログ](docs/usage.md#診断ログ)
- [技術情報 (デバイスの構成、TS Aggregation の設定)](docs/technical.md)
- 全文書の一覧は [docs/README.md](docs/README.md)
