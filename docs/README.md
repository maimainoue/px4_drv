# 文書の索引

`docs/` と関連ディレクトリの文書を、読む目的ごとに分けた一覧です。
利用方法と対応機種は [README.md](../README.md)、変更時の方針は [AGENTS.md](../AGENTS.md) にあります。

日付で始まる文書は、その日付の時点で何を確認し、何を未確認として残したかを保存する記録です。
後の変更でファイルの場所や判断が変わっている場合があるため、現在の仕様は日付のない文書とコードで確認してください。

## 利用者向けの手順

| 文書 | 内容 |
|---|---|
| [structure.md](structure.md) | リポジトリの構成と、OS ごとの役割の分担 |
| [supported_devices.md](supported_devices.md) | 対応機種の実装状況、未完了条件、製品の一覧、機種別の資料 |
| [install_windows.md](install_windows.md) | Windows (WinUSB) のインストールとアンインストール、内蔵 B-CAS カードリーダーの利用 |
| [install_linux.md](install_linux.md) | Linux のインストールとアンインストール、デバイスファイルの確認、pcscd 用ドライバ |
| [install_macos.md](install_macos.md) | macOS の DriverHost_PX4 のインストール、起動、`px4rec` による録画、アンインストール |
| [usage.md](usage.md) | 受信方法、ISDB-C / J.83B の受信、LNB 電源、診断ログ |
| [fork_changes.md](fork_changes.md) | このフォークの経緯と、版ごとの主な変更 |
| [technical.md](technical.md) | デバイスの構成と TS Aggregation の設定 |

## 機種別の資料

| 文書 | 内容 |
|---|---|
| [devices/t2hybrid.md](devices/t2hybrid.md) | Astrometa T2hybrid (`15f4:0135`) の利用手順 (ファームウェア、cx231xx との共存、Linux、Windows)、仕組みと実装 (選局手順、TS の転送、層構成)、実機で確認した範囲 |
| [t230c.md](t230c.md) | MyGica T230C2 (`0572:C68A`) のファームウェア、設定、ISDB-C / J.83B の制限、実機確認 |
| [t230c_linux_reference.md](t230c_linux_reference.md) | Linux 公開ドライバーから読み取った T230C の制御手順と方式の制限 |
| [t230c_requirements.md](t230c_requirements.md) | T230C 対応を始める時点の要件 (2026-10-30) |
| [siano_tuners.md](siano_tuners.md) | PX-S1UD V2.0 / PX-Q1UD (Siano RIO) の OS ごとの経路、ファームウェア、検証状況 |
| [devices/torne.md](devices/torne.md) | Sony CECH-ZD1 J (torne) の制御、カード UART、OS ごとの利用、実機試験 |
| [devices/dt295.md](devices/dt295.md) | PIXELA PIX-DT295 の仕組み (起動直後の機材、窓、機材内のポンプ、取り込みブロック)、Windows と macOS の提供方法と確認の要点、実装元と権利、実機試験 |
| [devices/dth11.md](devices/dth11.md) | BUFFALO DT-H11/U2 の仕組み (device モードだけで受信する理由、リンク暗号 CEPM、利用者の CoBDACom.dll からの資格情報の読み出し、番組の PID リスト)、設定、実装元と権利、実機試験 |
| [devices/dth71.md](devices/dth71.md) | BUFFALO DT-H71/U2 の ISDB-T (チューナー #0) の対応範囲、DT-H11/U2 との違い (キット、チューナーへの経路、ロックと C/N)、raw モードを扱わない理由、検証 |
| [devices/xz.md](devices/xz.md) | I-O DATA GV-MVP/XZ2 の仕組み (起動直後の機材の識別、書き込みが 4 バイトまでのリンク、初期化の表、機材内のポンプ、カード)、Windows と macOS の提供方法と確認の要点、実装元と権利、実機試験、前面の最小化が成立しなかった経緯 |
| [devices/fz.md](devices/fz.md) | I-O DATA GV-MVP/FZ 系 (GV-MVP/FZ、GV-MVP/FZ/WH、GV-MVP/FZ-LO、GV-DTX051) と GV-M2TV の対応範囲、MB86 共通層 (boot0 直接方式) の仕組み、内蔵カードの提供、ユーザーランドホストとカーネルドライバで確認した範囲 |
| [devices/tbs5530.md](devices/tbs5530.md) | TurboSight TBS 5530 (ISDB-T) の構成 (FX2 のブリッジ、CXD6822 と内蔵チューナー)、ファームウェアの扱い、実機で分かった落とし穴 (`SET_INTERFACE`、FIFO の不整合)、実機試験 |
| [devices/hz2w.md](devices/hz2w.md) | I-O DATA GV-MVP/HZ2W (ASICEN ASV5211) の現在の対応状況、構成、設定、検証の範囲、未確認の事項 |
| [devices/mactv.md](devices/mactv.md) | I-O DATA GV-MACTV (ASICEN ASV5211) の対応状況、構成、検証の範囲、未確認の事項 |
| [devices/hz2w_records.md](devices/hz2w_records.md) | HZ2W の調査と検証の記録: firmware の取り出し (`fwtool/asv5211fw`)、実機で分かったこと (起動、基板の情報、I2C の応答)、メーカー製ドライバーの静的解析、受信とカードの検証の詳細、実装前の計画 |
| [devices/ut100b.md](devices/ut100b.md) | Quixun QRS-UT100B (ASICEN ASV5211、HZ2W と同じブリッジ) の調査記録: 2 版の firmware での起動、warm の識別情報と EEPROM、起動時の GPIO、周期処理と機器が消える現象、内蔵 B-CAS カードの読み出し、TS の受信 (Linux の recfriio と Windows の BonDriver_HDP2)、64 ビット Windows でのドライバーの扱い、未確認の事項 |
| [devices/hz2w.md](devices/hz2w.md) | I-O DATA GV-MVP/HZ2W (ASICEN ASV5211) の対応に向けた実装資料。メーカー製ドライバーの解析結果、firmware の取り出し (`fwtool/asv5211fw`)、未確認の事項、参考資料とライセンス、実装の段階 |
| [devices/xcode_internal_card.md](devices/xcode_internal_card.md) | VIXS XCode6 搭載 STB (I-O DATA HVT-4KBC、SHARP 4S-C00AS1) の内蔵 ACAS/B-CAS リーダー。固定パスでの機種登録、`ioctl 0x25` のプロトコル、ライブ視聴中の同時アクセスに関する未確認事項 |

## 仕様

| 文書 | 内容 |
|---|---|
| [isdbc_tuning.md](isdbc_tuning.md) | PX-MLT 系の ISDB-C / J.83 Annex B の選局、チャンネル定義、Linux の拡張 ioctl |
| [../pcsc/README.md](../pcsc/README.md) | macOS / Linux 版の内蔵カードリーダー (IFD ハンドラー) の設計 |
| [../winusb/src/WinSCard_PX4/README.md](../winusb/src/WinSCard_PX4/README.md) | Windows 版の WinSCard_PX4 の設計 |

## 計画と残作業

| 文書 | 内容 |
|---|---|
| [restructure_plan.md](restructure_plan.md) | Linux / WinUSB / macOS の共通化、ログ、信号品質、ISDB-C / J.83B の計画と進捗 |
| [linux_pending_verification.md](linux_pending_verification.md) | Linux 実機での確認が残っている変更の一覧 |
| [20261129_t2hybrid_isdbc_investigation.md](20261129_t2hybrid_isdbc_investigation.md) | Astrometa T2hybrid (`15f4:0135`) の ISDB-C 受信の調査記録。標準の Linux ドライバーでの受信結果、公式 Windows ドライバーとの USB 通信の比較、GPIO と電源の再現、未確認の事項 |
| [20261129_t2hybrid_design.md](20261129_t2hybrid_design.md) | T2hybrid を受信機として取り込むための設計メモ。検証すべき仮説、`cx231xx` との共存、試験、段階ごとの中止条件。現行の仕様 (選局手順、TS の転送、層構成) は [devices/t2hybrid.md](devices/t2hybrid.md) へ移しました |
| [20261201_hz2w_receiver_design.md](20261201_hz2w_receiver_design.md) | GV-MVP/HZ2W の地上波受信を共通層へ取り込むための設計メモ。層構成、先に確かめるべき危険 (同時受信、カード通信との競合)、試験、段階ごとの中止条件 |
| [20261212_dth71_raw_design.md](20261212_dth71_raw_design.md) | DT-H71/U2 の ISDB-T で raw モード (復号しない全 TS) を選べるようにするための設計メモ。連続性エラーを避ける開始手順 (`e0` → `d` → raw) の置き場所、失敗時の扱い、試験、段階ごとの中止条件 |
| [20261206_fsusb2n_receiver_design.md](20261206_fsusb2n_receiver_design.md) | 慶安 KTV-FSUSB2N / KTV-FSPCIE (`0511:0029`、Empia EM2874、Fujitsu MB86A20S、NXP TDA18211HD/C2) の追加を検討するための設計メモ (下書き)。基板の目視、USB の観測 (起動、カード、TS の開始と停止)、カード APDU と TS の同時負荷の結果、recfsusb2n の扱い (通信手順の資料として読むことと、観測用にビルドして実行し、選局の計算の検証に使ったことを分けて記録)、先に確かめるべき危険、段階ごとの中止条件 |

## 内蔵カードリーダーの記録 (2026年7月)

[20260724_card_reader_work_index.md](20260724_card_reader_work_index.md) がこの日付の文書群の入口です。

| 文書 | 内容 |
|---|---|
| [20260724_decision_record.md](20260724_decision_record.md) | 確定した判断と、採用しなかった案 |
| [20260724_external_change_assessment.md](20260724_external_change_assessment.md) | Issue、Pull Request、派生ブランチの取り込み可否の調査 |
| [20260724_validation_record.md](20260724_validation_record.md) | 実機、コード、外部報告で確認した範囲と未確認の範囲 |
| [20260724_winusb_card_reader_implementation_history.md](20260724_winusb_card_reader_implementation_history.md) | WinUSB 版の実装が成立するまでの設計の選択 |
| [20260724_winusb_card_reader_debugging_history.md](20260724_winusb_card_reader_debugging_history.md) | WinUSB 版の初期実装で現れた症状の切り分け |
| [20260724_linux_card_reader_handover.md](20260724_linux_card_reader_handover.md) | Linux 版の実装を再開するための引き継ぎ |

## その他の記録

| 文書 | 内容 |
|---|---|
| [20260725_prepush_review.md](20260725_prepush_review.md) | WinUSB 版の大規模改修に対する push 前レビュー |
| [20260725_ringbuffer_purge_deadlock.md](20260725_ringbuffer_purge_deadlock.md) | 選局の繰り返しで TS リングバッファのパージが受信を止めた不具合 |
| [20261014_linux_card_reader_implementation_history.md](20261014_linux_card_reader_implementation_history.md) | Linux 版の内蔵カードリーダー対応の取り込みと修正 |
| [20261014_linux_card_reader_validation.md](20261014_linux_card_reader_validation.md) | Linux 版の内蔵カードリーダーの実機確認 |
| [20261018_isdbc_validation.md](20261018_isdbc_validation.md) | PX-MLT 系の ISDB-C 対応の取り込みと実機確認 |
| [20261018_official_windows_driver_analysis.md](20261018_official_windows_driver_analysis.md) | PX-Q3U4 の公式 Windows ドライバーの静的解析 |
| [20261113_common_fixes.md](20261113_common_fixes.md) | `ptx_chrdev` の cdev の寿命 (KASAN の use-after-free) と、torne の制御転送のバッファの修正 |
| [20261119_linux_userland_host.md](20261119_linux_userland_host.md) | macOS 版のホスト (`libusb`) を Linux でもビルドして動かす構成 (`PX4_USERLAND` マクロ) と、DT295 での確認結果 |
| [20261121_linux_other_kernels_validation.md](20261121_linux_other_kernels_validation.md) | Linux の別カーネル版 (Debian 12 のカーネル 6.1、Ubuntu 24.04 のカーネル 6.8) での検証 (QEMU の仮想マシンへ 10 台を USB パススルー。ビルド、DKMS、開始と停止、`kill -9`、`unbind`、`rmmod` と `insmod`、10 機材の 10 分の同時受信) |
| [20270101_mb86_retune_stale_ts.md](20270101_mb86_retune_stale_ts.md) | Linux の CECH-ZD1 J、GV-MVP/XZ 系、GV-MVP/FZ 系、PIX-DT295 で、受信中の再選局の後に前のチャンネルの TS が読み出される不具合の修正 |
| [20270101_linux_retune_stale_ts.md](20270101_linux_retune_stale_ts.md) | 同じ不具合の、GV-MVP/HZ2W、QRS-UT100B、TBS 5530、Astrometa T2hybrid、PX4 系、GV-MACTV での修正と、ISDB-C の共通の処理の修正 |
| [20270103_gv_mvp_az_investigation.md](20270103_gv_mvp_az_investigation.md) | 未対応の I-O DATA GV-MVP/AZ (`04bb:0544`) の調査記録。基板の構成、PIX-DT295 との照合、復調器の応答、応答しないチューナー、内蔵カードの動作と、電源切断後にカードの入れ直しを検出できない条件 (GV-MVP/FZ との比較) |
| [tools.md](tools.md) | 確認用ツール (`tools/`) の使い方: `ptx_tei_monitor` (長時間の受信を一定間隔で集計)、`ptx_chrdev_test` (1 回の受信の集計、TS の保存)、`px4card_test` (内蔵カードリーダーの試験)。選局のオプション、集計の仕様、終了コード |
