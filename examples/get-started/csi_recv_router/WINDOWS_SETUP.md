# Windows 10/11 実行手順 — ESP32-C5 1000 Hz Ping / CSI

この文書では、Windows上でESP32-C5用ファームウェアをビルド・書き込みし、10秒間のCSIを取得して解析するまでの手順を説明します。

## 1. 対象構成

- Windows 10またはWindows 11（64 bit）
- ESP32-C5
- ESP-IDF v5.5.6
- Python 3.10～3.13
- データ通信対応USBケーブル
- PowerShell

ESP32-C5側とPC側の通信速度は4,000,000 baudです。CSIファイルはリトルエンディアンのバイナリ形式なので、macOSで取得した`.csi`もWindowsでそのまま解析できます。

## 2. ESP-IDF環境の確認

EIMでv5.5.6をインストール・選択済みの場合は、ESP-IDF v5.5.6用のターミナルを開きます。

~~~powershell
eim list
eim select v5.5.6
idf.py --version
~~~

最後の表示が次であることを確認します。

~~~text
ESP-IDF v5.5.6
~~~

v6.1など別バージョンが表示される場合は、そのPowerShellを閉じ、v5.5.6を選択したESP-IDFターミナルを新しく開いてください。異なるESP-IDFの`export`を同じPowerShellで重ねて実行しないでください。

## 3. プロジェクトフォルダへ移動

配置先が`C:\work\esp-csi-1`の場合の例です。実際の配置場所に読み替えてください。

~~~powershell
Set-Location "C:\work\esp-csi-1\examples\get-started\csi_recv_router"
Get-Item .\CMakeLists.txt
~~~

`CMakeLists.txt`が表示されることを確認します。`esp-csi-1`リポジトリ直下ではビルドできません。

VS Codeを使う場合も、このフォルダを直接開きます。

~~~powershell
code .
~~~

## 4. PC側Python環境

PowerShellの実行ポリシーに影響されないよう、仮想環境をactivateせずPythonを直接実行します。

~~~powershell
py -3.13 -m venv .venv
& .\.venv\Scripts\python.exe -m pip install --upgrade pip
& .\.venv\Scripts\python.exe -m pip install -r requirements.txt
~~~

Python 3.13がない場合は、`py -0p`でインストール済みバージョンを確認し、`py -3.12`などへ変更します。

## 5. COMポート確認

ESP32-C5を接続して次を実行します。

~~~powershell
& .\.venv\Scripts\python.exe .\tools\capture_csi.py --list-ports
~~~

表示例:

~~~text
COM5    USB JTAG/serial debug unit    USB VID:PID=303A:1001 ...
~~~

以降の`COM5`は、実際に表示されたポートへ置き換えてください。デバイスマネージャーの「ポート（COMとLPT）」からも確認できます。

## 6. ESP32-C5とWi-Fiの設定

初回または新しいビルドフォルダでは、ターゲットを明示します。

~~~powershell
idf.py set-target esp32c5
idf.py menuconfig
~~~

`Example Configuration`で接続するWi-FiのSSIDとパスワードを設定して保存します。Ping先はDHCPで取得したデフォルトゲートウェイになるため、IPアドレスの手動設定は不要です。

`sdkconfig.defaults`には1000 Hz動作用として次が設定されています。

- FreeRTOS tick: 1000 Hz
- CPU: 240 MHz
- UART: 4,000,000 baud
- Wi-Fi省電力: 無効（実行時設定）
- TX AMPDU: 有効
- RX AMPDU: 無効
- 動的Wi-Fi TXバッファ: 64

## 7. ビルドと書き込み

~~~powershell
idf.py -p COM5 build flash
~~~

成功時は最後に次のような表示が出ます。

~~~text
Hash of data verified.
Hard resetting via RTS pin...
Done
~~~

`COM5`を開けない場合は、ESP-IDF Monitor、Tera Term、VS Codeのシリアルモニターなどを閉じてから再実行します。

## 8. CSI取得

このプログラムのUART出力はテキストではなくバイナリです。`idf.py monitor`、Tera Term、PuTTYでは保存せず、専用ツールを使用します。

~~~powershell
& .\.venv\Scripts\python.exe .\tools\capture_csi.py COM5 -o .\captures\csi_001.csi
~~~

キャプチャツールがRTSでESP32-C5を自動リセットし、Wi-Fi接続後に10秒間測定します。正常終了すると次を生成します。

- `captures\csi_001.csi`: タイムスタンプとCSI生データを含むバイナリ
- `captures\csi_001.csi.json`: Ping・CSI・欠落数の集計

自動リセットできない基板では次を実行し、表示後にEN/Resetボタンを1回押します。

~~~powershell
& .\.venv\Scripts\python.exe .\tools\capture_csi.py COM5 -o .\captures\csi_001.csi --no-reset
~~~

## 9. CSI解析

1フレームを1行として、受信タイムスタンプとCSI生配列を同じCSVへ保存します。

~~~powershell
& .\.venv\Scripts\python.exe .\tools\analyze_csi_binary.py .\captures\csi_001.csi
~~~

生成物:

- `captures\csi_001.frames.csv`: タイムスタンプ、経過時間、RSSI、CSI生配列
- `captures\csi_001.summary.json`: 周波数、間隔、連番、破損検査結果

`frames.csv`は約10,000行なのでExcelでも開けます。`csi_raw`列は次の順番です。

~~~text
[虚部0, 実部0, 虚部1, 実部1, ...]
~~~

実部・虚部・振幅・位相を1複素値ずつ展開する場合は、次を実行します。

~~~powershell
& .\.venv\Scripts\python.exe .\tools\analyze_csi_binary.py .\captures\csi_001.csi --long-csv
~~~

`captures\csi_001.subcarriers.csv`が生成されます。10,000フレーム×114複素値では約114万行となり、Excelの1シート上限1,048,576行を超えます。このファイルはPython、Power BI、データベースなどで処理してください。

## 10. 正常値の目安

集計JSONでは次を確認します。

| 項目 | 期待値 |
| --- | ---: |
| ping_expected | 10000 |
| ping_attempted | 10000 |
| ping_sent | 10000 |
| ping_send_failed | 0 |
| csi_processed | 約10000（無線環境依存） |
| csi_dropped | 0 |
| pc_sequence_gaps | 0 |
| ping_actual_hz | 約1000 |
| csi_actual_hz | 約1000（平均値） |

Echo Reply数はルーターの負荷や無線環境に依存します。CSIの平均取得周波数が1000 Hzでも、すべてのCSIが正確に1 ms間隔になるわけではありません。

## 11. トラブルシューティング

### `CMakeLists.txt not found`

開いているフォルダが違います。次へ移動してから実行します。

~~~powershell
Set-Location "C:\work\esp-csi-1\examples\get-started\csi_recv_router"
~~~

### `This chip is ESP32-C5, not ESP32`

ターゲット指定がESP32になっています。

~~~powershell
idf.py set-target esp32c5
~~~

### `Access is denied`またはCOMポートを開けない

別のプログラムがCOMポートを使用しています。ESP-IDF Monitor、VS Code Monitor、Tera Term、PuTTYを終了します。COM番号が変わっていないか`--list-ports`でも確認します。

### キャプチャがタイムアウトする

次を順に確認します。

1. Wi-FiのSSID・パスワード
2. PC側が4,000,000 baudで開いていること
3. ESP32-C5が通常起動していること
4. `--no-reset`を付けて手動でEN/Resetを押す
5. USBハブを外し、PCへ直接接続する

### PowerShellでスクリプトのactivateが拒否される

activateは不要です。この説明書どおり`.venv\Scripts\python.exe`を直接実行してください。

### `.csi`をテキストエディターで開くと文字化けする

正常です。`.csi`はバイナリです。`analyze_csi_binary.py`でCSVへ変換してください。

## 12. 毎回の実行手順

2回目以降は次の3コマンドで実行できます。

~~~powershell
Set-Location "C:\work\esp-csi-1\examples\get-started\csi_recv_router"
& .\.venv\Scripts\python.exe .\tools\capture_csi.py COM5 -o .\captures\csi_001.csi
& .\.venv\Scripts\python.exe .\tools\analyze_csi_binary.py .\captures\csi_001.csi
~~~

ファームウェアを変更していない場合、毎回`build flash`する必要はありません。
