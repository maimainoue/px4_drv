# I-O DATA GV-MACTV (ASICEN ASV5211) の記録

## この資料の位置づけ

GV-MACTV は、同じ USB ブリッジ (ASICEN ASV5211) を使う GV-MVP/HZ2W と
QRS-UT100B の系列に属する、地デジ単チューナーの機種です。
手順と値は、ユーザーランドの実装 (recasv) で実機確認した記録が正で、
この資料は px4_drv での実装範囲と確認範囲をまとめたものです。

## 機器の概要

| 項目 | 内容 |
|---|---|
| USB ブリッジ | ASICEN ASV5211 (HZ2W、QRS-UT100B と同じ) |
| フロントエンド | Sony SMT-MJ110 (復調 I2C 0x30、チューナーは復調器の中継で送る) |
| カードの IC | ASIE5606 (I2C 0x48、版レジスタの値 0x06)。HZ2W／UT100B の 0x4a と異なる |
| cold の USB ID | 1738:5211 (ASV5211 系共通で、ディスクリプターでは区別できない) |
| warm の USB ID | 04bb:0523 |
| TS のエンドポイント | bulk IN 0x81 |
| 純正 firmware | Mac 用ドライバーの IODataLoader.kext から取り出す版 (SHA-256 201cc078…、起動アドレス 0x538d)。fwtool の既知の版に登録済み |

## 実機で確認した事項 (recasv)

- cold へ純正 firmware を送ると warm (04bb:0523) で再列挙する。HZ2W の版の
  firmware でも起動し、フロントエンドの挙動は変わらなかった
- 起動の順序は、フロントエンドの電源と初期化の後に ASIC のリセットを送る形で、
  ASIC (0x48) が版 0x06 で応答する。GPIO bit4 が ASIC のリセット線 (Low 有効) で、
  FE 電源列が bit4 を Low にするため、リセットのパルスで High へ戻ることが応答の条件
- 選局は ch16、21 から 27 でロックし (C/N は ch27 で約 29.1 dB)、TS は
  同期外れ・TEI・連続性エラーなしで取れた。ch24 だけ受信量が約半分で、原因は未調査
- TS の開始は、ASIC のレジスタ 0x05 へ 0x81 を書き、0x10 から 0x1f へ
  ガード付きで 0 を書いた後、フィルタ経路と要求 0x06 の順。シードの書き込みと
  チューナー認証は、この機種では使わない
- 内蔵カードは、アドレスを 0x48 に変えるだけで QRS-UT100B の手順が動き、
  ATR、カード情報、ECM とも成功した
- 周期処理 (ASIC のレジスタ 0x04 の読みを 437.5 ms ごと、要求 0x22 を約 6 秒ごと) が
  要り、止めると約 25 秒で機器が USB から消える。閉じる手順を送った後は止めても残る
- 要求 0x19 (生 I2C 読み) は純正 firmware で制御パイプが固まるため、この機種の
  経路では使わない。生ターゲット 0xf0 のフレームもこの基板では届かない

## firmware の送り方 (利用者向け)

カーネルモジュールは firmware 送信後の機器 (warm) だけを扱うため、使う前に
cold (1738:5211) へ firmware を送る必要がある。送り方は 2 つある。

- **確認プログラム (Linux、実機確認済み)**: `tests/mactv_hw_test.c` は、引数に
  firmware のファイル (fwtool で取り出した純正 firmware) を渡すと、起動
  アドレス 0x538d で送って warm の再列挙を待つ。受信の確認まで一通り行う
  プログラムで、送るだけの用途にも使える
- **DriverHost_PX4 の ASV5211 用の定義 (実機未確認)**: cold の定義
  (Type="ASV5211") は HZ2W、QRS-UT100B と共通で、`Asv5211Firmware` に
  純正 firmware を、`Asv5211BootIndex` に `0x538d` を設定する。既定値の
  `0x5583` は HZ2W の版の起動アドレスで、純正 firmware では使わない
  (HZ2W の版の firmware を送る場合は既定値のままで、GV-MACTV も起動する)

## px4_drv での実装

| 層 | 場所 | 状態 |
|---|---|---|
| ブリッジ共通層 | driver/common/asv5211 | 既存をそのまま使う |
| DES 解除と区切り | driver/common/asie5606 (asie5606_stream) | 既存をそのまま使う |
| 内蔵カード | driver/common/hz2w (hz2w_card) | アドレス欄 (hz2w_card_init_addr) を追加し、0x48 で使う |
| 周期処理のカード状態 | driver/common/hz2w (hz2w_keepalive_card_state_addr) | アドレスを渡す形を追加 |
| 基板とフロントエンド | driver/common/mactv (mactv_core) | 新規。模擬機材の自動試験 (tests/mactv_core_test.c) まで |
| Linux のデバイス | driver/linux (mactv_device、px4_usb の MACTV_USB_DEVICE) | 段階3で実装。QRS-UT100B のバックエンドと同じ形 (単チューナー、URB の輪、px4_card) で、デバイス名は mactvvideo。段階4でカーネル経由の実機確認まで完了 |
| ホストのデバイス | host/devices | 未実装 |

## px4_drv での実機確認 (段階2、2026-12-30)

ユーザーランド (libusb、tests/mactv_hw_test.c) で、cold への firmware 送信から
閉じる手順までを通した。確認できた事項:

- mactv_board_open、選局とロック (ch27 で C/N 約 29.9 dB、ch16 で約 29.5 dB)、
  閉じる手順後の再オープンが動く
- hz2w_card の交換方式 (ページ切替) がアドレス 0x48 でそのまま通る。
  ATR (3b f0 12 00 ff 91 81 b1 7c 45 1f 03 99)、IFS の S ブロック、
  初期設定 (90 30、61 バイト、SW 9000)、カード情報 (90 32、19 バイト、SW 9000) が、
  受信の前と受信中の両方で成功した
- mactv_prepare_stream のガード付き書き込みは、共通層の形 (1 バイトごとに
  nonce を取り直し、r は 0xcd 固定) で DES の鍵が固定鍵に一致した
  (recasv の形との符号化の違いは問題にならなかった)
- 受信は ch27 の 15 秒で 154,776 パケット (再同期 2 回、読み飛ばし 17 バイト、
  TEI 0、連続性エラー 3)、ch16 の 10 秒で 115,208 パケット (再同期 1 回、
  TEI 0、連続性エラー 0)。受け始めに捨てるバイト数は 0 のままで問題なかった
- 受信側は非同期の bulk 転送を複数張る形が要る。同期の転送を 1 本で回した
  初回は、転送の境界ごとに FIFO が溢れて再同期が多発した (15 秒で 527 回)。
  カーネル側は URB の輪で受けるため、この問題はユーザーランド側の実装の話

## カーネル経由の実機確認 (段階4、2026-12-30)

VM の Linux (カーネル 6.1) で px4_drv を読み込み、/dev/mactvvideo0 と
/dev/px4card 経由で確認した。確認できた事項:

- モジュールの読み込みで機器が掴まれ、受信機とカードリーダーが登録される
- カード (tools/px4card_test): ATR が一致し、往復 13 回が失敗なし
- 受信 (tools/ptx_chrdev_test、ch27、15 秒): 161,748 パケット、TEI 0、
  連続性の飛び 0、同期外れ 0。C/N の生値は 5403 (約 29.3 dB)
- モジュールを外した後も機器は USB に残り、ユーザーランドの確認プログラムが
  そのまま使えた (閉じる手順が効いている)

## 未確認の事項

- 長時間の受信と、ch24 の受信量が少ない原因 (recasv でも未調査)
- ホスト (DriverHost) 側のデバイス実装
