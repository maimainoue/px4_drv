# px4_drv のインストールとアンインストール (Linux)

Linux のカーネルドライバの手順です。対応機種と概要は [README に戻る](../README.md) を参照してください。

## インストール (Linux)

### 1. ファームウェアの抽出とインストール (手動インストール時のみ)

> [!IMPORTANT]  
> **px4_drv を Debian パッケージや DKMS を使用してインストールする際、ファームウェアは自動的にインストールされます。**  
> **Debian パッケージや DKMS を使用してインストールを行う場合は、この手順をスキップしてください。**

事前に unzip, gcc, make がインストールされている必要があります。

	$ cd fwtool
	$ make
	$ wget http://plex-net.co.jp/plex/pxw3u4/pxw3u4_BDA_ver1x64.zip -O pxw3u4_BDA_ver1x64.zip
	$ unzip -oj pxw3u4_BDA_ver1x64.zip pxw3u4_BDA_ver1x64/PXW3U4.sys && rm pxw3u4_BDA_ver1x64.zip
	$ ./fwtool PXW3U4.sys it930x-firmware.bin && rm PXW3U4.sys
	$ sudo mkdir -p /lib/firmware && sudo cp it930x-firmware.bin /lib/firmware/
	$ cd ../

または、抽出済みのファームウェアを利用することもできます。

	$ sudo mkdir -p /lib/firmware && sudo cp ./etc/it930x-firmware.bin /lib/firmware/

### 2. ドライバのインストール

px4_drv は、Linux 4.15 (Ubuntu 18.04 の初期カーネル) 以降のカーネルでビルドできます。  
一部の Linux ディストリビューションでは、別途 udev のインストールが必要になる場合があります。
	
#### Debian パッケージを使用してインストール (強く推奨)

Debian パッケージを使用してインストールすると依存パッケージも自動インストールされるほか、DKMS のソースコード管理も透過的に行われます。  
Ubuntu / Debian 環境では Debian パッケージを使用してインストールすることを強く推奨します。

	$ wget https://github.com/tsukumijima/px4_drv/releases/download/v0.7.1/px4-drv-dkms_0.7.1_all.deb
	$ sudo apt install -y ./px4-drv-dkms_0.7.1_all.deb

上記コマンドで、px4_drv の Debian パッケージをインストールできます。

> [!TIP]  
> 手動で Debian パッケージを生成することもできます。  
> `./build_deb.sh` を実行すると、`./build_deb.sh` の一つ上層のディレクトリに `px4-drv-dkms_0.7.1_all.deb` という名前の Debian パッケージが生成されます。  
> ```
> $ ./build_deb.sh
> $ sudo apt install -y ../px4-drv-dkms_0.7.1_all.deb
> ```
> 上記コマンドで、生成した px4_drv の Debian パッケージをインストールできます。
>  
> `./build_deb.sh` が呼ぶ `dkms mkdeb` は、Debian 13 の dkms 3.2.2 には存在せず、その環境では Debian パッケージを生成できません。  
> `dkms mkdeb` がある環境 (Ubuntu 22.04 の dkms 2.8.7 で確認) で生成してください。生成したパッケージは、Debian 13 の dkms 3.2.2 へインストールできることを確認しています。  
> そのほかのディストリビューションや dkms の版での動作は未確認です (経緯: [#36](https://github.com/maimainoue/px4_drv/issues/36))。

#### DKMS を使用してインストールする

gcc, make, カーネルソース/ヘッダ, dkms がインストールされている必要があります。

	$ sudo cp -a ./ /usr/src/px4_drv-0.7.1
	$ sudo dkms add px4_drv/0.7.1
	$ sudo dkms install px4_drv/0.7.1

#### DKMS を使用せずにインストールする

事前に gcc, make, カーネルソース/ヘッダがインストールされている必要があります。

> [!WARNING]  
> DKMS を使用せずにインストールした場合、**カーネルのアップデート時にドライバが自動で再ビルドされないため、アップデート後に再度インストールを行う必要があります。**  
> **可能な限り DKMS を使用してインストールすることをおすすめします。**

	$ cd driver
	$ make
	$ sudo make install
	$ cd ../

### 3. 確認

#### 3.1 カーネルモジュールのロードの確認

**下記のコマンドを実行し、`px4_drv` から始まる行が表示されれば、カーネルモジュールが正常にロードされています。**

	$ lsmod | grep -e ^px4_drv
	px4_drv                81920  0

**何も表示されない場合は、下記のコマンドでカーネルモジュールを明示的にロードしてから、再度上記のコマンドを実行して確認を行ってください。**

	$ sudo modprobe px4_drv

それでもカーネルモジュールが正常にロードされない場合は、インストールから再度やり直してください。

> [!IMPORTANT]  
> **px4_drv や Linux カーネルの更新後、px4_drv は自動再ロードされない場合があります。**  
> **px4_drv や Linux カーネルを更新した際は、可能な限りすぐに PC を再起動することを強く推奨します。**   
> すぐに再起動ができない状況では、必ず `sudo modprobe px4_drv` を実行してください。  
> (当然ですが、録画予約のある時間帯に px4_drv や Linux カーネルを更新するべきではありません。)

#### 3.2 デバイスファイルの確認

インストールに成功し、カーネルモジュールがロードされた状態でデバイスが接続されると、`/dev/` 以下にデバイスファイルが作成されます。  
下記のようなコマンドで確認できます。

##### PLEX PX-W3U4/W3PE4/W3PE5 を接続した場合

	$ ls /dev/px4video*
	/dev/px4video0  /dev/px4video1  /dev/px4video2  /dev/px4video3

チューナーは、`px4video0` から ISDB-S, ISDB-S, ISDB-T, ISDB-T というように、SとTが2つずつ交互に割り当てられます。

##### PLEX PX-Q3U4/Q3PE4/Q3PE5 を接続した場合

	$ ls /dev/px4video*
	/dev/px4video0  /dev/px4video2  /dev/px4video4  /dev/px4video6
	/dev/px4video1  /dev/px4video3  /dev/px4video5  /dev/px4video7

チューナーは、`px4video0` から ISDB-S, ISDB-S, ISDB-T, ISDB-T, ISDB-S, ISDB-S, ISDB-T, ISDB-T というように、S と T が2つずつ交互に割り当てられます。

##### PLEX PX-MLT5PE / e-Better DTV02A-5TS-P を接続した場合

	$ ls /dev/pxmlt5video*
	/dev/pxmlt5video0  /dev/pxmlt5video2  /dev/pxmlt5video4
	/dev/pxmlt5video1  /dev/pxmlt5video3

すべてのチューナーにおいて、ISDB-T と ISDB-S のどちらも受信可能です。

##### PLEX PX-MLT8PE を接続した場合

	$ ls /dev/pxmlt8video*
	/dev/pxmlt8video0  /dev/pxmlt8video3  /dev/pxmlt8video6
	/dev/pxmlt8video1  /dev/pxmlt8video4  /dev/pxmlt8video7
	/dev/pxmlt8video2  /dev/pxmlt8video5

すべてのチューナーにおいて、ISDB-T と ISDB-S のどちらも受信可能です。

##### PLEX PX-M1UR を接続した場合

	$ ls /dev/pxm1urvideo*
	/dev/pxm1urvideo0

すべてのチューナーにおいて、ISDB-T と ISDB-S のどちらも受信可能です。

##### PLEX PX-S1UR を接続した場合

	$ ls /dev/pxs1urvideo*
	/dev/pxs1urvideo0

すべてのチューナーにおいて、ISDB-T のみ受信可能です。

##### e-Better DTV03A-1TU を接続した場合

	$ ls /dev/isdbt2071video*
	/dev/isdbt2071video0

すべてのチューナーにおいて、ISDB-T のみ受信可能です。

##### e-Better DTV02-1T1S-U/DTV02A-1T1S-U を接続した場合

	$ ls /dev/isdb2056video*
	/dev/isdb2056video0

すべてのチューナーにおいて、ISDB-T と ISDB-S のどちらも受信可能です。

> [!NOTE]  
> ロット番号 2309 以降の DTV02A-1T1S-U を接続した場合でも、デバイスファイル名は `/dev/isdb2056video*` となります。  
> `/dev/isdb2056nvideo*` ではないので注意してください。

##### e-Better DTV02A-4TS-P を接続した場合

	$ ls /dev/isdb6014video*
	/dev/isdb6014video0  /dev/isdb6014video2
	/dev/isdb6014video1  /dev/isdb6014video3

すべてのチューナーにおいて、ISDB-T と ISDB-S のどちらも受信可能です。

##### MyGica T230C / T230A を接続した場合

	$ ls /dev/px4video*
	/dev/px4video0

受信できるのは ISDB-C のみです (T230C と T230A は J.83B も選局できますが、実機の J.83B 信号では未確認です)。T230C と T230A は、チューナーを 1 つ持ちます。

##### PLEX PX-S1UD V2.0 / PX-Q1UD を接続した場合

	$ ls /dev/sianovideo*
	/dev/sianovideo0  /dev/sianovideo1  /dev/sianovideo2  /dev/sianovideo3

受信できるのは ISDB-T のみで、USB function ごとに 1 つのデバイスファイルが作成されます。PX-S1UD V2.0 の USB function は 1 つ、PX-Q1UD は 4 つです。
PX-W3U4 などの `/dev/px4video*` と番号が混ざらないよう、別の名前を使います。どのファイルがどの USB function に対応するかは接続順で決まるため、特定の受信機を使いたい場合は `udevadm info -a /dev/sianovideo0` で USB のポート位置を確認してください。
Linux 標準の `smsusb` ドライバーも同じ USB ID に結び付くため、先に `smsusb` から unbind する必要があります。DKMS と deb でのインストールでは、`/etc/modprobe.d/px4-siano-blacklist.conf` で `smsusb` と `smsdvb` の自動ロードを止めます。他の Siano 製 DVB 受信機を `smsusb` で使っている場合は、このファイルを削除してください。詳細は [Siano の別紙](siano_tuners.md) を参照してください。

##### Sony CECH-ZD1 J を接続した場合

	$ ls /dev/tornevideo*
	/dev/tornevideo0

受信できるのは ISDB-T のみです。

##### PIXELA PIX-DT295 (Rev.01 / Rev.02) を接続した場合

	$ ls /dev/dt295video*
	/dev/dt295video0  /dev/dt295video1

受信できるのは ISDB-T のみで、1 台につき 1 つのデバイスファイルが作成されます (上の例は 2 台を接続した場合です)。
起動直後の機材だけが対象です。詳細は [DT295 の別紙](devices/dt295.md) を参照してください。

##### I-O DATA GV-MVP/XZ を接続した場合

	$ ls /dev/xzvideo*
	/dev/xzvideo0

受信できるのは ISDB-T のみで、1 台につき 1 つのデバイスファイルが作成されます。
起動直後の機材だけが対象です。詳細は [XZ の別紙](devices/xz.md) を参照してください。

##### TurboSight TBS 5530 を接続した場合

	$ ls /dev/tbs5530video*
	/dev/tbs5530video0

受信できるのは ISDB-T と ISDB-C です。接続のたびにファームウェア `dvb-usb-id5530.fw` を送るため、`/lib/firmware` に置いてください。
詳細は [TBS 5530 の別紙](devices/tbs5530.md) を参照してください。

### 4. 内蔵 B-CAS カードリーダーの利用

**v0.7.0 以降、pcscd 用ドライバ (`px4-drv-pcsc`) を別途インストールすることで、内蔵カードリーダーを外付けカードリーダー同様に利用できるようになりました！**  
内蔵 B-CAS カードリーダーを使わない場合は、この手順は不要です。

> [!NOTE]  
> Mirakurun などを Docker 環境で稼働させている場合は、pcscd をホストとコンテナのどちらで動かすかによって、ドライバのインストール先が異なります。  
> 先に [Docker 環境からカードリーダーにアクセスする場合](#docker-環境からカードリーダーにアクセスする場合) をお読みください。 

#### pcscd 用ドライバ (px4-drv-pcsc) のインストール

Releases から、CPU アーキテクチャに合った Debian パッケージ (amd64 か arm64) をダウンロードし、pcscd と一緒にインストールします。  
Ubuntu 20.04 以降と、同じ世代以降の Debian 系ディストリビューションで動作します。

	$ wget https://github.com/tsukumijima/px4_drv/releases/download/v0.7.1/px4-drv-pcsc_0.7.1_amd64.deb
	$ sudo apt install -y ./px4-drv-pcsc_0.7.1_amd64.deb pcscd
	$ sudo udevadm trigger --subsystem-match=px4card
	$ sudo udevadm settle
	$ sudo systemctl restart pcscd

`udevadm` の2行は、すでに接続しているチューナーのカードリーダーを、新しくインストールした pcscd から開けるようにするためのものです。

> [!NOTE]  
> 基本的に、**異なるバージョンの px4_drv と px4-drv-pcsc を混在させて利用することはできません。** 必ず同一バージョンのドライバで揃えてください。    
> また、**px4_drv と px4-drv-pcsc を更新した後は、必ず pcscd を再起動してください。**

> [!IMPORTANT]  
> **PX4 系・PX-MLT 系チューナーでは、カードの抜き差しを検出するため、pcscd が内蔵カードリーダーを認識している間は、チューナーを使っていなくてもチューナー本体に給電されます。**  
> Ubuntu や Debian 標準の pcscd は、カードリーダーを使用するアプリケーションの終了から約1分で自動停止するため、給電もあわせて停止します。
> 
> 一方、 **Docker コンテナ内などで pcscd を常駐させている場合は、pcscd の動作中は給電が継続します。**  
> pcscd を Docker コンテナで運用する際のチューナーへの常時給電を避けたい方は、pcscd をホスト側で実行してカードリーダー利用終了後に自動停止できるようにするか、内蔵カードリーダーが不要であれば px4-drv-pcsc 自体をコンテナ上から削除してください。
> 
> USB バスパワーで動作する DTV02A-1T1S-U / PX-M1UR / DTV03A-1TU などでは、受信回路に給電されるのはチューナーを使っている間だけです (DTV03A-1TU は実機での動作を確認できていません)。

> [!TIP]  
> ソースからビルドしてインストールすることもできます。  
> C++17 に対応したコンパイラー、make 、pkg-config 、pcsc-lite の開発用ヘッダー (Debian / Ubuntu では `libpcsclite-dev`) が必要です。  
> ```
> $ make -C pcsc
> $ sudo make -C pcsc install
> ```

#### 内蔵カードリーダーの認識を確認

B-CAS カードを挿した状態で、`pcsc-tools` の `pcsc_scan` を実行します。

	$ sudo apt install -y pcsc-tools
	$ pcsc_scan

次のように、内蔵カードリーダーの名前の下に `Card inserted` と、末尾に `B-CAS Card` の判定が表示されれば利用可能です。  
確認が完了したら、Ctrl+C で `pcsc_scan` を終了します。

```
 Reader 0: PLEX PX-W3U4 Smart Card Reader [ID: CD65353E4231AA77] (000001711009061) 00 00
  Event number: 0
  Card state: Card inserted, 
  ATR: 3B F0 12 00 FF 91 81 B1 7C 45 1F 03 99
(中略)
Possibly identified card (using /usr/share/pcsc/smartcard_list.txt):
3B F0 12 00 FF 91 81 B1 7C 45 1F 03 99
	Japanese Chijou Digital B-CAS Card (pay TV)
```

> [!TIP]  
> リーダー名の `[ID: ...]` は、Windows 版のリーダー名の `(ID: ...)` と同じ値になるよう設計されています。  
> Windows と Linux の両方で、同じチューナー機器を共通の ID で識別できます。

#### 内蔵カードリーダーが認識されない場合

- **カードリーダーが表示されない:** `ls /dev/px4card/` で、カードリーダーのデバイスファイルが存在するかを確認してください。  
  デバイスファイルが存在しない場合は、インストールした px4_drv が内蔵カードリーダーに対応したバージョンかを確認してください。  
  デバイスファイルが存在する場合は、以下のコマンドを再度実行してください。  
  ```
  $ sudo udevadm trigger --subsystem-match=px4card
  $ sudo udevadm settle
  $ sudo systemctl restart pcscd
  ```
- **`Card state` が `Card inserted` にならない:** B-CAS カードの向き (裏表) と、奥まで挿し込まれているかを確認してください。
- **リーダー名に `[ID: ...]` が入っていない:** カーネルモジュールを読み込み直したときなどに発生します。pcscd を再起動することで解消されます。

それでもカードリーダーが表示されない場合は、`journalctl -u pcscd` で pcscd のログを確認してください。  
デバイスファイルのオープンに失敗した際には `open(...) failed` と、その理由が出力されます。

#### root 以外のサービスから使う場合 (Ubuntu 24.04 / Debian 13 以降)

Ubuntu 24.04 / Debian 13 以降の pcscd は、接続してきたプログラムを polkit で検証し、ログインしていないユーザーからの接続を拒否します。  
このため、Mirakurun / EDCB を一般ユーザー権限 (root 以外) の systemd サービスとして稼働させている場合、カードリーダーにアクセスできなくなります。

> [!NOTE]  
> この問題は内蔵カードリーダー固有の問題ではなく、外付けカードリーダーでも同様に発生します。  
> カードリーダーへのアクセスが拒否された場合、pcscd のログに `is NOT authorized for action: access_pcsc` が出力されます。  
> なお、Ubuntu 22.04 / Debian 12 以前の pcscd は当該チェックを行わないため、この設定を記述する必要はありません。

カードリーダーへのアクセスが拒否される場合には、次の polkit ルールを `/etc/polkit-1/rules.d/50-pcscd-recorder.rules` に配置し、  
systemd サービスの起動ユーザー (この例では `mirakurun`) がカードリーダーにアクセスできるように設定してください。

```js
polkit.addRule(function(action, subject) {
    if ((action.id == "org.debian.pcsc-lite.access_pcsc" ||
         action.id == "org.debian.pcsc-lite.access_card") &&
        subject.user == "mirakurun") {
        return polkit.Result.YES;
    }
});
```

> [!NOTE]  
> recisdb などの受信ソフトウェアは、カードリーダーのデバイスファイルには直接アクセスせず、pcscd 経由で間接的にアクセスします。  
> チューナーデバイスへのアクセスに必要な `video` グループとは異なり、recisdb を実行するユーザーを `pcscd` グループに追加する必要はありません。

#### Docker 環境からカードリーダーにアクセスする場合

Docker 環境からカードリーダーにアクセスするには、ホストの pcscd を使うか、コンテナ内で pcscd を立ち上げるかの2つの方法があります。

- **コンテナ内で pcscd を動かす (Mirakurun の既定の構成):** コンテナのイメージにドライバを追加してビルドし直します
- **ホストの pcscd を使う:** イメージはそのままで済みますが、ホストとコンテナの pcsc-lite のバージョンが異なる場合は接続できないことがあります

> [!WARNING]  
> 事前に px4_drv のカーネルモジュールがホスト側にインストールされている必要があります。  
> ホストとコンテナの両方で pcscd を起動するとカードリーダーへのアクセスが競合し、どちらか一方が正常に動作しなくなってしまいます。

##### コンテナ内で pcscd を動かす

Mirakurun の公式イメージには pcscd 用ドライバが入っていないため、事前に px4-drv-pcsc の Debian パッケージを追加したイメージを作成します。  
起動用の `docker-compose.yml` は Mirakurun 公式のものをベースに、`image` だけをこのイメージに変更してください。  

```dockerfile
# arm64 環境では "amd64" を "arm64" に変更してください
FROM chinachu/mirakurun:latest
ADD https://github.com/tsukumijima/px4_drv/releases/download/v0.7.1/px4-drv-pcsc_0.7.1_amd64.deb /tmp/
RUN dpkg -i /tmp/px4-drv-pcsc_0.7.1_amd64.deb && rm /tmp/px4-drv-pcsc_0.7.1_amd64.deb
```

完了したら、ホストの pcscd を停止します。

	$ sudo systemctl disable --now pcscd.socket pcscd.service

> [!NOTE]  
> 全てのチューナー機器が取り外されると、`/dev/px4card` はディレクトリごと消滅します。  
> `/dev/px4card` だけをコンテナへマウントしてしまうと、USB を抜き差しした後にデバイスファイルがコンテナから見えなくなってしまう可能性があります。  
> 公式の Docker Compose に従い、`/dev` 全体をマウントしてください。

##### ホストの pcscd を使う

事前に pcscd 用ドライバをホストマシンに [インストール](#pcscd-用ドライバ-px4-drv-pcsc-のインストール) しておいてください。

その後、コンテナ内では pcscd を起動させず、代わりにホスト上の pcscd のソケットディレクトリをコンテナ内にマウントします。  
Mirakurun の場合は、環境変数 `DISABLE_PCSCD=1` を設定した上で、`/var/run/pcscd:/var/run/pcscd` をコンテナ内にマウントしてください。

> [!WARNING]  
> Mirakurun 公式の `docker-compose.yml` のようにソケットファイル (`pcscd.comm`) だけをマウントすると、ホストの pcscd が再起動した際にコンテナから接続できなくなります。  
> 必ず `/var/run/pcscd` ディレクトリごとコンテナへマウントしてください。  
> また、ホストとコンテナの pcsc-lite のバージョンが大きく異なると接続できないことがあります。その場合は、コンテナ内で pcscd を動かす構成を検討してください。


## アンインストール (Linux)

### 1. チューナーとカードリーダーを使っているプロセスの停止

**px4_drv のカーネルモジュールは、チューナーやカードリーダーのデバイスファイルが開かれている間はアンロードできません。**  
Mirakurun や EDCB などの録画ソフトウェアを停止したうえで、pcscd も停止してください。  
pcscd は、内蔵カードリーダーを認識している間、カードリーダー用デバイスファイル (`/dev/px4card/*`) を開き続けています。

	$ sudo systemctl stop pcscd.socket pcscd.service

Docker コンテナ内で pcscd を動かしている場合は、そのコンテナを停止してください。

### 2. pcscd 用ドライバ (px4-drv-pcsc) のアンインストール

px4-drv-pcsc をインストールしていない場合は、この手順は不要です。

#### Debian パッケージを使用してインストールした場合

	$ sudo apt purge px4-drv-pcsc

#### ソースコードからビルドしてインストールした場合

	$ sudo make -C pcsc uninstall

> [!NOTE]  
> Docker イメージに px4-drv-pcsc を追加していた場合は、Dockerfile から px4-drv-pcsc をインストールする行を削除し、イメージをビルドし直してください。

### 3. ドライバのアンインストール

#### Debian パッケージを使用してインストールした場合

	$ sudo modprobe -r px4_drv
	$ sudo apt purge px4-drv-dkms

#### DKMS を使用してインストールした場合

	$ sudo modprobe -r px4_drv
	$ sudo dkms remove px4_drv/0.7.1 --all
	$ sudo rm -rf /usr/src/px4_drv-0.7.1

> [!IMPORTANT]  
> **Debian パッケージや DKMS でのアンインストールでは、ロード中のカーネルモジュールはアンロードされません。**  
> `modprobe -r` を実行せずにアンインストールすると、ディスク上のファイルが削除された後も、PC を再起動するまで古いカーネルモジュールが動作し続けます。  
> この状態で別のバージョンの px4_drv をインストールすると、動作中のカーネルモジュールと px4-drv-pcsc のバージョンが食い違うため、必ず先にアンロードしてください。

#### DKMS を使用せずにインストールした場合

	$ cd driver
	$ sudo make uninstall
	$ cd ../

`make uninstall` は、カーネルモジュールをアンロードしてから、インストール済みのすべてのカーネル向けのカーネルモジュールを削除します。

> [!TIP]  
> `modprobe -r` や `make uninstall` が `Module px4_drv is in use` で失敗した場合は、チューナーかカードリーダーを使っているプロセスが残存しています。  
> [1. の手順](#1-チューナーとカードリーダーを使っているプロセスの停止) で停止したプロセスを確認してから、再度実行してください。

### 4. ファームウェアのアンインストール

> [!NOTE]  
> **px4_drv を Debian パッケージや DKMS を使用してインストールした場合、ファームウェアは自動的にアンインストールされます。**  
> Debian パッケージや DKMS を使用してインストールを行った場合は、この手順はスキップしてください。

	$ sudo rm /lib/firmware/it930x-firmware.bin

### 5. pcscd の再開

外付けカードリーダーを引き続き利用する場合は、[1. の手順](#1-チューナーとカードリーダーを使っているプロセスの停止) で停止した pcscd を再開してください。  
なお、ドライバのアンインストール後に PC を再起動した場合、pcscd も外付けカードリーダーの接続に合わせて再度自動的に起動するため、手動での起動は不要です。

	$ sudo systemctl start pcscd.socket
