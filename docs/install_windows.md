# px4_drv のインストールとアンインストール (Windows)

Windows (WinUSB) 版の手順です。対応機種と概要は [README に戻る](../README.md) を参照してください。

## インストール (Windows)

Windows (WinUSB) 版のドライバは、OS にチューナーを認識させるための inf ファイルと、px4_drv 専用の BonDriver、ドライバの実体でチューナー操作を司る DriverHost_PX4 から構成されています。

**ビルド済みのアーカイブは [tsukumijima/DTV-Builds](https://github.com/tsukumijima/DTV-Builds) からダウンロードできます。**  
または、winusb フォルダにある build.ps1 を実行して、ご自分でビルドしたものを使うこともできます (Visual Studio 2022 が必要です) 。

### 1. 自己署名証明書のインストール

Driver フォルダには、各機種ごとのドライバのインストールファイル (.inf) が配置されています。  
ドライバをインストールする前に cert-install.jse を実行し、自己署名証明書をインストールしてください。

自己署名証明書をインストールして信頼することで、自己署名証明書を使用して署名されたドライバも、（自己署名証明書をアンインストールするまでは）通常の署名付きドライバと同様に信頼されるようになります。

cert-install.jse が Smart App Control や関連付けの変更などにより実行できない場合は、管理者権限の Windows Terminal または PowerShell を開き、ビルド済みアーカイブ内の Driver フォルダに移動した上で、下記コマンドを実行してください。

```powershell
certutil.exe -addstore Root ".\px4_drv_winusb.cer"
certutil.exe -addstore TrustedPublisher ".\px4_drv_winusb.cer"
```

### 2. ドライバのインストール

自己署名証明書をインストールしたあとは、公式ドライバと同様の手順でインストールできると思います（公式ドライバは事前にアンインストールしてください）。

具体的には、デバイスマネージャーからチューナーデバイスを選択し、右クリックメニューの [ドライバーの更新] → [コンピューターを参照してドライバーを検索] から、inf ファイルが入っている Driver フォルダを指定してください。[ドライバーが正常に更新されました] と表示されていれば OK です。

### 3. BonDriver の配置

チューナーの機種に応じた BonDriver を配置します。

- PX4/PX5 シリーズの機種: `BonDriver_PX4`
- PX-MLT シリーズの機種・DTV02A-4TS-P・DTV02A-5TS-P: `BonDriver_PX-MLT`
- DTV02A-1T1S-U: `BonDriver_ISDB2056`
- DTV02A-1T1S-U (ロット番号 2309 以降): `BonDriver_ISDB2056N`
- DTV03A-1TU: `BonDriver_ISDBT2071`
- PX-M1UR: `BonDriver_PX-M1UR`
- PX-S1UR: `BonDriver_PX-S1UR`
- PX-S1UD V2.0: `BonDriver_PX-S1UD` (実験的)
- PX-Q1UD: `BonDriver_PX-Q1UD` (実験的、4チューナーの並列受信は実機未確認)
- MyGica T230C (0572:C68A): `BonDriver_T230C` (実験的、ISDB-C / J.83B)
- MyGica T230A (0572:689A): `BonDriver_T230C` (実験的、ISDB-C / J.83B。J.83B は実機未確認。T230C と同じ BonDriver が両方の機種を扱う)
- Sony CECH-ZD1 J: `BonDriver_Torne` (実験的、ISDB-T のみ)
- PIXELA PIX-DT295 (Rev.01、Rev.02): `BonDriver_DT295` (実験的、ISDB-T のみ。起動直後の機材だけが対象)
- PIXELA PIX-DT181-PU0: `BonDriver_DT181` (実験的、ISDB-T のみ。ISDB-S 側は未対応。ファームウェア `dt181.bin` を、`fwtool` で公式アプリから作って `DriverHost_PX4.exe` と同じフォルダへ置く。[別紙](devices/dt181.md)を参照)
- I-O DATA GV-MVP/XZ: `BonDriver_XZ` (実験的、ISDB-T のみ。起動直後の機材だけが対象)
- I-O DATA GV-MVP/HZ2W: `BonDriver_HZ2W` (実験的、ISDB-T 2 系統。HZ2W 用の firmware を、`DriverHost_PX4.ini` の `Type="ASV5211"` の定義 (`Asv5211Firmware`) のとおりに置く。Windows の実機で確認した)
- Quixun QRS-UT100B: `BonDriver_UT100B` (実験的、ISDB-T のみ。HZ2W 用の firmware を、`DriverHost_PX4.ini` の `Type="ASV5211"` の定義 (`Asv5211Firmware`) のとおりに置く)
- I-O DATA GV-MACTV: `BonDriver_MACTV` (実験的、ISDB-T のみ。firmware は QRS-UT100B と同じ置き方で、純正の firmware を使う場合は `Asv5211BootIndex` を `0x538d` にする。Windows の実機は未確認)
- BUFFALO DT-H11/U2: `BonDriver_DTH11` (実験的、ISDB-T のみ。device モードだけ。純正の `CoBDACom.dll` を利用者が用意して、`DriverHost_PX4.exe` と同じフォルダへ置く。[別紙](devices/dth11.md)を参照)
- BUFFALO DT-H71/U2: `BonDriver_DTH71` (実験的、ISDB-T のみ。ISDB-S 側は未対応。device モードだけで、`CoBDACom.dll` の置き方は DT-H11/U2 と同じ。[別紙](devices/dth71.md)を参照)
- Keian KTV-FSUSB2N / KTV-FSPCIE: `BonDriver_FSUSB2N` (実験的、ISDB-T 1 系統 (UHF 13〜62ch) と内蔵 B-CAS カード。ファームウェアは不要。`Keian-KTV-FSUSB2N.inf` を導入する。実機の確認範囲は [設計と実機確認](20261206_fsusb2n_receiver_design.md) を参照)
- TurboSight TBS 5530: `BonDriver_TBS5530` (実験的、ISDB-T。ISDB-C は `BonDriver_TBS5530.ini` と `DriverHost_PX4.ini` の設定を変えると受信できる (Windows は実機未確認)。ファームウェア `dvb-usb-id5530.fw` を `DriverHost_PX4.exe` と同じフォルダへ置く)

お使いの PC に合うビット数のフォルダの中のファイルを**すべて**選択し、TVTest や EDCB などのソフトウェアが指定する BonDriver の配置フォルダにコピーします。  
BonDriver と同じフォルダに DriverHost_PX4.exe / DriverHost_PX4.ini / it930x-firmware.bin があることを確認してください。Keian KTV-FSUSB2N / KTV-FSPCIE (`BonDriver_FSUSB2N`) はファームウェアを使わないため、`it930x-firmware.bin` の確認は不要です。Siano RIO のパッケージには `isdbt_rio.inp` と `LICENCE.siano` も含まれます。T230C の Si2168 / Si2141 のファームウェアは再配布できないため、[T230C の説明](t230c.md)に従って配置してください。

使用にあたり、特段 ini ファイルの設定変更などは必要ありません。ソフトウェアごとにチャンネルスキャンを行えばそのまま視聴できます。  
なお、BonDriver の ini ファイル内の `DisplayErrorMessage` を 1 に設定すると、オリジナル同様にエラー発生時にメッセージボックスを表示します。

### 4. 内蔵 B-CAS カードリーダーの利用

**v0.6.0 以降、winUSB 版 px4_drv 専用の WinSCard.dll を TVTest.exe や EpgDataCap_Bon.exe と同じフォルダに配置することで、内蔵カードリーダーが利用できるようになりました！**

PX-S1UD V2.0、PX-Q1UD、MyGica T230C、TurboSight TBS 5530 は内蔵カードリーダーを搭載していないため、B-CAS カードには外付けカードリーダーが必要です。

Sony CECH-ZD1 J の内蔵 B-CAS カードスロットも `Sony CECH-ZD1 J Smart Card Reader` として利用できます。torne は地上デジタル専用で、BS / CS の受信には対応していません。

PIXELA PIX-DT295 の内蔵 B-CAS カードスロットも、`PIXELA PIX-DT295 Rev.01 Smart Card Reader` (Rev.02 は `PIXELA PIX-DT295 Rev.02 Smart Card Reader`) として利用できます。DT295 は地上デジタル専用で、BS / CS の受信には対応していません。

PIXELA PIX-DT181-PU0 の内蔵 B-CAS カードスロットも、`PIXELA PIX-DT181-PU0 Smart Card Reader` として利用できます。DT181 は地上デジタルだけを受信でき、BS / CS の受信には対応していません。

I-O DATA GV-MVP/XZ の内蔵 B-CAS カードスロットも、`I-O DATA GV-MVP/XZ Smart Card Reader` として利用できます。GV-MVP/XZ は地上デジタル専用で、BS / CS の受信には対応していません。

機種別の BonDriver フォルダに同梱されている `WinSCard.dll` を、TVTest や EDCB など、B-CAS カードを利用するアプリケーションの実行ファイルと同じフォルダにコピーしてください。

> [!NOTE]  
> **Windows が認識している外付けカードリーダーと内蔵カードリーダーは併用できます。**  
> カードリーダーの一覧には内蔵カードリーダー、外付けカードリーダーの順で表示されます。  

> [!NOTE]  
> **リモートデスクトップ接続中に、チューナーを接続した PC 側の外付けカードリーダーが見つからなくなる場合があります。**  
> RDP のスマートカードリダイレクトが有効なセッションでは、Windows 標準の WinSCard API が接続元 PC 側のカードリーダーを参照するためです。  
> [Windows 標準の対処方法](https://learn.microsoft.com/ja-jp/azure/virtual-desktop/redirection-configure-smart-cards)として、リモート デスクトップ接続の「オプションの表示」→「ローカル リソース」→「詳細」からスマートカードのチェックを外すか、接続先 PC の `gpedit.msc` で「コンピューターの構成」→「管理用テンプレート」→「Windows コンポーネント」→「リモート デスクトップ サービス」→「リモート デスクトップ セッション ホスト」→「デバイスとリソースのリダイレクト」→「スマート カード デバイスのリダイレクトを許可しない」を有効にしてください。  
> 内蔵カードリーダーへの通信は、`DriverHost_PX4.exe` が接続先 PC の WinUSB デバイスと直接行うため、RDP のスマートカードリダイレクトを経由しません。  
> ただし、`WinSCard.dll` を配置していても、外付けカードリーダーを選んだ処理は Windows 標準の WinSCard API へ引き渡されます。この場合は RDP の設定に従い、接続元 PC 側のカードリーダーだけが外付けカードリーダーとして表示されることがあります。

> [!WARNING]  
> **アプリケーション側のビット数 (32bit/64bit) と `WinSCard.dll` のビット数を合わせる必要があります。**  
> また、すでに別実装の `WinSCard.dll` を配置している場合は、元の DLL を退避してから入れ替えてください。  
> 同じフォルダで2つの `WinSCard.dll` を併用することはできません。

> [!TIP]  
> `WinSCard.dll` の追加・退避後、TVTest ではカードリーダーエラーが発生することがありますが、これは過去使っていたカードリーダーにアクセスできなくなったことによるエラーですので、異常ではありません。  
> **「設定」→「TSプロセッサー」→「デフォルトフィルター」のセレクトボックスで利用するカードリーダー名を選択し、TVTest を再起動すると、そのカードリーダーに挿入された B-CAS カードを使ってスクランブル解除を行えます。**  

> [!TIP]  
> **PC に複数のチューナーを接続している場合、TVTest では複数の内蔵カードリーダーを認識します。** B-CAS カードを挿入したチューナーの内蔵カードリーダーを選択してください。  
> **内蔵カードリーダーを使うために、PC に接続されているすべてのチューナーに B-CAS カードを挿入する必要はありません。** 内蔵カードリーダーは、受信中チューナーと異なるデバイスでも利用できます。

torne では受信に使う `BonDriver_Torne.dll` と B-CAS カードを挿したリーダーを、TVTest で別々に選べます。TS プロセッサーの「デフォルトフィルター」で `Sony CECH-ZD1 J Smart Card Reader` を選び、TVTest を再起動してください。

DT295 でも、受信に使う `BonDriver_DT295.dll` と B-CAS カードを挿したリーダーを、TVTest で別々に選べます。TS プロセッサーの「デフォルトフィルター」で `PIXELA PIX-DT295 Rev.01 Smart Card Reader` (または Rev.02) を選び、TVTest を再起動してください。

GV-MVP/XZ でも、受信に使う `BonDriver_XZ.dll` と B-CAS カードを挿したリーダーを、TVTest で別々に選べます。TS プロセッサーの「デフォルトフィルター」で `I-O DATA GV-MVP/XZ Smart Card Reader` を選び、TVTest を再起動してください。

> [!NOTE]  
> `WinSCard.dll` は必要に応じて同じフォルダの `DriverHost_PX4.exe` を起動し、内蔵カードリーダーとの通信を仲介します。  
> 複数の TVTest や EDCB プロセスが同じカードへ接続した場合も、APDU と PC/SC トランザクションはカード単位で直列に処理されます。


## アンインストール (Windows)

### 1. ドライバのアンインストール

デバイスマネージャーからチューナーデバイス（ PLEX PX-W3PE5 ISDB-T/S Receiver Device (WinUSB) のような名前）を選択します。  
その後、右クリックメニュー → [デバイスのアンインストール] から、[このデバイスのドライバー ソフトウェアを削除します] にチェックを入れて、ドライバをアンインストールしてください。

### 2. 自己署名証明書のアンインストール

ドライバのインストール時にインストールした自己署名証明書をアンインストールするには、cert-uninstall.jse を実行します。アンインストールするとドライバが信頼されなくなってしまうので、十分注意してください。
