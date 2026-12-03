# 構成と OS 境界

リポジトリのディレクトリと、OS ごとの役割の分担です。概要は [README に戻る](../README.md) を参照してください。

| パス | 役割 | 利用 OS |
|---|---|---|
| `driver/common/` | IT930x、復調器、チューナー、TS、固定小数点の信号計算など、OS 非依存の C コード | Linux カーネル / WinUSB / macOS |
| `driver/linux/` | USB 登録、カーネル内受信スレッド、chardev、ioctl、Linux の電源・寿命管理 | Linux |
| `host/common/`, `host/core/`, `host/devices/` | 共通の C++ デバイス、受信機、制御・配信サーバー | WinUSB / macOS |
| `winusb/` | WinUSB 転送、BonDriver、WinSCard、INF、Windows ビルドと配布 | Windows |
| `macos/` | libusb / POSIX 転送、Unix socket、`px4rec`、macOS ビルド (Linux でも、ユーザーランド版の確認用にビルドできる。[別紙](20261119_linux_userland_host.md)) | macOS |
| `fwtool/`, `tools/` | ファームウェア補助、診断・TS 解析ツール | ツールごとに異なる |
| `tests/`, `winusb/tests/`, `macos/tests/` | 共通プロトコル、状態遷移、OS 別ビルドの自動試験 | 対象ごとに異なる |
| `docs/` | 検証記録、機種別の手順、設計計画 | 全 OS |

`driver/common/` はハードウェア制御の共有部です。USB API、カーネル chardev、BonDriver、socket は OS ごとの境界に残し、受信機の生成は `host/core/device_factory.cpp` に集約しています。ファイル移動と段階別の完了状況は [再構成計画](restructure_plan.md)を参照してください。
