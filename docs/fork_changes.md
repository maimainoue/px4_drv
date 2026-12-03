# このフォークの変更点

このフォークの経緯と、版ごとの主な変更です。概要は [README に戻る](../README.md) を参照してください。

## このフォークについて

本家 [nns779/px4_drv](https://github.com/nns779/px4_drv) は 2021 年以降メンテナンスされておらず、残念ながら [nns779](https://github.com/nns779) 氏自身もネット上から失踪されています。  
このフォークは、各々のフォークに散逸していた有用な変更を一つにまとめ、継続的にメンテナンスしていくことを目的としています。

### 変更点 (WinUSB 版)

動作確認は Windows 10 / Windows 11 (x64) で行っています。

#### 新デバイス対応・機能追加

- PX-Q3PE5 に対応し、inf ファイルを追加
- [hendecarows 氏のフォーク](https://github.com/hendecarows/px4_drv) での更新を取り込み、DTV02A-1T1S-U (ロット番号 2309 以降を含む) / DTV03A-1TU / PX-M1UR / PX-S1UR に対応 (v0.5.0 以降 / DTV03A-1TU のみ v0.5.2 以降)
- PX-MLT5PE のリブランド品である DTV02A-5TS-P (USB Product ID: 0x924e) に対応し、inf ファイルを追加 (v0.6.1 以降)
- 各機種の内蔵 B-CAS カードリーダーを利用するためのドライバを追加 (v0.6.0 以降)
  - 同梱の `WinSCard.dll` を利用するアプリケーションの実行ファイルと同じフォルダに配置すると、内蔵カードリーダーを優先して利用できるようになる
  - Windows が認識している外付けカードリーダーも引き続き利用できる
- PX-MLT 系チューナー (PX-MLT5PE / PX-MLT8PE / DTV02A-4TS-P / DTV02A-5TS-P) において、ケーブルテレビ (トランスモジュレーション方式: ISDB-C) とスカパー！プレミアムサービス光 (J.83 Annex B) の受信に対応 (v0.7.0 以降)
  - [n0atl 氏のフォーク](https://github.com/n0atl/px4_drv) と [aoiro-labo 氏のフォーク](https://github.com/aoiro-labo/px4_drv) で進められていた対応を基にしている
  - 受信方法は [ケーブルテレビ (ISDB-C) / スカパー！プレミアムサービス光 (J.83B) の受信](usage.md#ケーブルテレビ-isdb-c--スカパープレミアムサービス光-j83b-の受信) を参照のこと
- Siano RIO 系の PX-S1UD V2.0 / PX-Q1UD に対応し、inf ファイルを追加 (実験的)
- MyGica T230C (USB `0572:c68a`) の ISDB-C / J.83B 受信に対応し、inf ファイルを追加 (実験的、J.83B は実機未確認)
- MyGica T230A (USB `0572:689a`) の ISDB-C 受信に対応し、inf ファイルを追加 (実験的、Windows と macOS は実機未確認)
- Sony CECH-ZD1 J (torne) の ISDB-T 受信と、内蔵 B-CAS カードスロットの WinSCard 対応を追加
- DriverHost_PX4 に、ログレベル・カテゴリ・JSON Lines 形式の出力、TS 統計、選局から最初の TS までの時間の内訳、USB 転送履歴を追加

#### 設定ファイル・ドライバ構成ファイルの改善

- inf ファイルをより分かりやすい名前に変更
- inf ファイルに自己署名を行い、自己署名証明書のインストールだけで正式なドライバーと認識されるように
  - 以前は署名がないためインストール時にドライバー署名の強制の無効化が必要だったが、事前に自己署名証明書を適切な証明書ストアにインストールしておけばこの作業が不要になる
  - ref: https://mevius.5ch.net/test/read.cgi/avi/1577466040/104-108
- 自己署名証明書のインストール・アンインストールスクリプトを追加
  - 拡張子が .jse となっているが、これは PowerShell スクリプトにダブルクリックで実行させるための JScript コードを先頭の行に加えたもの
- inf ファイルを ARM 版 Windows でもインストールできるようにする
  - 実機がないので試せていないけど、おそらくインストールできるはず
  - ref: https://mevius.5ch.net/test/read.cgi/avi/1625673548/762
- 地上波の ChSet に物理 53ch ～ 62ch の定義を追加
  - 物理 53ch ～ 62ch は地上波の割り当て周波数から削除されているが、現在も ”イッツコムch10” など、一部ケーブルテレビの自主放送の割り当て周波数として使われている
- BS/CS の ChSet に2022年3月開局の BS 新チャンネル（BS松竹東急・BSJapanext・BSよしもと）の定義を追加
- BS/CS の ChSet で、BS23/TS1 と BS23/TS3 の TSID が入れ替わっていたのを修正
- `BonDriver_PX-MLT.ini` に、LNB 給電を有効にするための `LNBPower` の設定を追記
- inf ファイルを改善し、チューナーをタスクトレイの「ハードウェアの安全な取り外し」に表示しないようにする (v0.4.3 以降)
  - ref: https://mevius.5ch.net/test/read.cgi/avi/1666581918/207
- BS/CS の ChSet に2024年10月～2025年1月に行われた BS トランスポンダ再編後の物理チャンネル情報を反映 (v0.5.2 以降)

#### ドライバの品質改善

- エラー発生時の MessageBox を表示しない設定を追加
  - BonDriver の ini 内の `DisplayErrorMessage` を 1 に設定すると今まで通り MessageBox が表示される
- バージョン情報が DLL のプロパティに表示されないのを修正
- https://github.com/tsukumijima/px4_drv/pull/2 をマージし、PX4 系チューナーで地上波の受信機を開く順番によってドロップが発生することがある問題を修正
- PX4 系チューナーを複数台接続したとき、使っていない方のチューナーの基板にも電源が入ったままになる問題を修正 (v0.6.0 以降)
  - ref: https://github.com/tsukumijima/px4_drv/issues/36
- 受信機の割り当て処理の不具合により、空いている受信機があっても `no receivers available` のエラーで選局できなくなることがある問題を修正 (v0.6.0 以降)
  - ref: https://github.com/tsukumijima/px4_drv/issues/38
- チャンネル切り替え、USB の切断・再接続、内蔵カードリーダーとの同時利用に関する安定性を改善 (v0.6.0 以降)
- BonDriver の ini の節に `=` を含まない行があると、設定の読み込みが無限ループに陥る問題を修正 (v0.7.0 以降)
- コピー型の `GetTsStream()` で、呼び出し元のバッファを越えて TS を書き込むことがある問題を修正 (v0.7.0 以降)
- DriverHost_PX4 のログファイルの末尾に、前回起動時のログが残る問題を修正 (v0.7.0 以降)
- PX-M1UR などの USB バスパワーで動作するチューナーで、内蔵カードリーダーを使っている間に未使用の受信回路へ給電され、同じ PC に接続した別のチューナーの受信品質が下がることがある問題を修正 (v0.7.1 以降)

#### ビルド・ドキュメント

- ビルドとパッケージングを全自動で行うスクリプトを追加
- README（このページ）に WinUSB 版のインストール方法などを追記
  - Visual Studio 2022 が入っていれば、build.ps1 を実行するだけで全自動でビルドからパッケージングまで行える (Build Tools だけの環境でも、`vswhere -products *` で検出して動く)
- fwtool: PX-W3PE5 / PX-Q3PE4 / PX-Q3PE5 / PX-W3U4 / PX-Q3U4 / PX-MLT5PE / PX-MLT8PE の2021年版公式 Windows ドライバからのファームウェア抽出に対応 (v0.6.0 以降)
  - 既定の抽出済みファームウェアで問題なく動作することが知られているため、特段実用性はない

### 変更点 (macOS 版)

- Apple Silicon (ARM) および Intel Mac 向けのユーザー空間デーモン `DriverHost_PX4` と、録画コマンド `px4rec` を追加
  - libusb を用いた USB デバイスアクセスと、UNIX ドメインソケットによる IPC を実装
  - Windows WinUSB 版と `host/` の受信機・サーバー実装を共有します。利用できる機種は上の対応状況表で確認してください
- `px4rec C` による ISDB-C の選局と、TSMF の TS 番号の指定に対応 (実験的)
- `px4rec J` による J.83 Annex B の H001〜H105 選局に対応。地域別の中心周波数は `--freq-khz` で指定できます (実機未確認)

### 変更点 (Linux 版)

動作確認は Ubuntu 22.04 LTS (x64) で行っています。

#### 新デバイス対応・機能追加

- [techmadot 氏のフォーク](https://github.com/techmadot/px4_drv) の更新を取り込み、PX-M1UR / PX-S1UR に対応
- [otya 氏のフォーク](https://github.com/otya128/px4_drv) での更新を取り込み、BS/CS の選局で相対 TS 番号に加えて TSID も指定できるように
- [hendecarows 氏のフォーク](https://github.com/hendecarows/px4_drv) での更新を取り込み、DTV03A-1TU に対応 (v0.5.4 以降)
- チップ構成が一部変更された、ロット番号 2309 (2023年9月) 以降の DTV02A-1T1S-U に対応 (v0.4.5 以降)
- PX-MLT5PE のリブランド品である DTV02A-5TS-P (USB Product ID: 0x924e) に対応 (v0.6.0 以降)
- 各機種の内蔵 B-CAS カードリーダーを利用するためのドライバを追加 (v0.7.0 以降)
  - 別途 `px4-drv-pcsc` ドライバをインストールすることで、pcscd から内蔵カードリーダーを認識・利用できるようになる
  - pcscd が既定で認識している外付けカードリーダーも引き続き利用できる
-  PX-MLT 系チューナー (PX-MLT5PE / PX-MLT8PE / DTV02A-4TS-P / DTV02A-5TS-P) において、WinUSB 版と同じくケーブルテレビ (トランスモジュレーション方式: ISDB-C) とスカパー！プレミアムサービス光 (J.83 Annex B) の受信に対応 (v0.7.0 以降)
  - 受信方法は [ケーブルテレビ (ISDB-C) / スカパー！プレミアムサービス光 (J.83B) の受信](usage.md#ケーブルテレビ-isdb-c--スカパープレミアムサービス光-j83b-の受信) を参照のこと
- Siano RIO 系の PX-S1UD V2.0 / PX-Q1UD と、MyGica T230C2 の ISDB-C / J.83B 受信を `/dev/px4video*` として追加 (実験的、カーネルビルドのみ確認)
- Sony CECH-ZD1 J の ISDB-T 受信を `/dev/tornevideo*` として追加 (実験的、Linux 6.1、6.8、6.12 で受信とカードを確認)
- ソースコードを OS 非依存の `driver/common/` と Linux 固有の `driver/linux/` に分け、WinUSB 版・macOS 版とチップ制御のコードを共有

#### ドライバの品質改善

- [otya 氏のフォーク](https://github.com/otya128/px4_drv) での更新を取り込み、安定性と互換性を改善
- [kznrluk 氏のフォーク](https://github.com/kznrluk/px4_drv) の更新を取り込み、Linux カーネル 6.4 系以降の API 変更に対応
- https://github.com/tsukumijima/px4_drv/pull/3 をマージし、`ctrl_timeout` をモジュールパラメーターに追加 (v0.4.1 以降)
- https://github.com/tsukumijima/px4_drv/pull/6 をマージし、Linux カーネル 6.8 系以降の API 変更に対応 (v0.4.4 以降)
- DTV02A-4TS-P / PX-M1UR / PX-S1UR のデバイスファイルのパーミッションが 644 になっていたのを、他の機種と同じ 664 に修正 (v0.4.5 以降)
- ロット番号 2309 以降の DTV02A-1T1S-U で、復調器 (TC90522) の初期化と終了の処理が抜けていたのを修正 (v0.5.0 以降)
- Digibest 製チューナーに常に USB 電源を供給するようにし、USB の省電力機能によってチューナーの動作が不安定になる問題を改善 (v0.5.1 以降)
- https://github.com/tsukumijima/px4_drv/pull/20 をマージし、UBSAN を有効にしたカーネルで、dmesg に誤検知の警告が出る問題を修正 (v0.5.3 以降)
- 新しい GCC を使う Oracle Linux 9 などでビルドできない問題を修正 (v0.5.4 以降)
- https://github.com/tsukumijima/px4_drv/pull/33 をマージし、IBT (Indirect Branch Tracking) 対応に伴う `objtool` の検査強化により、Linux 6.15 系などでモジュールをビルド・ロードできない問題に対応 (v0.5.5 以降)
  - 当初は保守的に Linux 6.15.4 以降でのみ `module_init()` と `module_exit()` を使っていたが、これらは古いカーネルでも利用できるため、v0.6.0 以降ではカーネル版による分岐を削除して統一した
- https://github.com/tsukumijima/px4_drv/pull/37 をマージし、Linux カーネル 6.19 系以降でビルドできない問題に対応 (v0.5.6 以降)
- https://github.com/tsukumijima/px4_drv/pull/40 をマージし、モジュールパラメーター `multi_device_power_control_mode` の値の範囲の検査が誤っていたのを修正 (v0.6.0 以降)
- PX4 系チューナーを複数台接続したとき、使っていない方のチューナーの基板にも電源が入ったままになる問題を修正 (v0.6.0 以降)
  - ref: https://github.com/tsukumijima/px4_drv/issues/36
- チャンネル切り替え、USB の切断・再接続に関する安定性を改善 (v0.6.0 以降)
- IT930x の GPIO の設定の書き込みに一度失敗すると、USB を抜き差しするまで同じ設定をやり直せなくなる問題を修正 (v0.7.0 以降)
- PX-S1UR / DTV03A-1TU で、チューナーを開く処理が途中で失敗したときに、基板の電源が入ったまま残る問題を修正 (v0.7.0 以降)
- Linux 4.15 (Ubuntu 18.04 の初期カーネル) 以降でビルドできるように修正 (v0.7.0 以降)
- WinUSB 版と同じく、PX-S1UR を ISDB2056 系の共通処理に統合し、設計の異なる DTV03A-1TU (ISDBT2071) を単独の実装に分離 (v0.7.0 以降)
- 少なくとも PX-W3U4 で、チューナーを使っていない間にカードを抜いても、挿入済みのまま検出され続ける問題を修正 (v0.7.1 以降)
- PX-M1UR などの USB バスパワーで動作するチューナーで、内蔵カードリーダーを使っている間に未使用の受信回路へ給電され、同じ PC に接続した別のチューナーの受信品質が下がることがある問題を修正 (v0.7.1 以降)
- 内蔵カードリーダーのカード検出が一時的に失敗すると、録画中の復号がその録画の終わりまで再開しなくなることがある問題を修正 (v0.7.1 以降)
- pcscd の起動時や USB の接続直後に、内蔵カードリーダーが認識されないことがある問題を修正 (v0.7.1 以降)

#### ビルド・ドキュメント

- Debian パッケージ (.deb) の作成とインストールに対応
- DKMS でのインストール時にファームウェアを自動でインストールするように変更
- README (このページ) に Debian パッケージからのインストール方法などを追記
- https://github.com/tsukumijima/px4_drv/pull/27 をマージし、新しいカーネルをインストールしたときに、DKMS の後処理が使用中のドライバをアンロードしてしまう問題を修正 (v0.5.3 以降)
- https://github.com/tsukumijima/px4_drv/pull/29 をマージし、Ubuntu 24.04 で DKMS の後処理が `99-px4video.rules` と `it930x-firmware.bin` を削除してしまう問題を修正 (v0.5.4 以降)
