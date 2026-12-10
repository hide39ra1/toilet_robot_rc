# Toilet Robot RC

## ROS 2 マッピング

マッピング担当者の [toilet_robot_ros2 の develop ブランチ](https://github.com/emperorMiffy/toilet_robot_ros2/tree/develop) を、`ros2/toilet_robot_ros2` にサブモジュールとして登録しています。

```bash
git submodule update --init -- ros2/toilet_robot_ros2
```

Jetsonでマッピング用パッケージをビルドしたあと、このリポジトリのルートから起動します。

```bash
bash ros2/start_mapping.sh
```

この機体のLiDARの取り付け位置・ロール・ピッチは0に固定し、ROS 2ドライバーの角度を車体座標に合わせるためヨーを180°（π rad）補正しています。RViz2の固定フレームを `base_link` にすると、正面の測距点は `/scan` に残り、後方150°は除外されます。LiDARのポートを変更するときは、起動コマンドの末尾にデバイスパスを指定できます。

JetsonのROS 2 JazzyでLiDARのスキャンから地図を作ります。地図作成中の機体は手押しまたはラジコンで動かします。[起動と地図保存の手順](https://github.com/emperorMiffy/toilet_robot_ros2/blob/345bdae56e2be6a080c18330eead0408ee4d2e50/README.md)

## 地図編集と地点指定ナビゲーション

地図編集用の `edit_map.py` で壁・通行可・未確認セルを編集し、ステーション・地点A・地点Bを登録します。走行用の `drive.py` は保存済みの地図と地点を読み込みます。Jetson・Nav2・ESP32を使った実機の起動手順は [ナビゲーションのREADME](ros2/navigation/README.md) にあります。

## 操作と配線

| F-06A | ESP32 | 用途 |
| --- | --- | --- |
| CH1 | GPIO4 | CH5がOFFなら横移動、ONなら左右旋回 |
| CH2 | GPIO5 | 前後移動と通信断の判定 |
| CH3 | GPIO6 | 前後・横の出力上限はOFFで80%、ONで100%。旋回はOFFで64%、ONで80% |
| CH4 | GPIO7 | 通常走行では操作不要。車輪テストの許可に使用 |
| CH5 | GPIO8 | CH1の横移動／左右旋回を切り替える |
| CH6 | GPIO9 | 予備 |

通常走行は、起動時や受信異常からの復帰時にスティックが中立で安定するまで待ちます。旋回から横移動に切り替えるときは、CH1を中央に戻してから操作します。

## PlatformIO

| 環境 | 動作 |
| --- | --- |
| `esp32-s3-devkitc-1` | 既定。受信ログを表示する |
| `wheel-test` | CH4で許可し、シリアルで `1`（FL）、`2`（FR）、`3`（RL）、`4`（RR）のいずれか1文字を改行付きで送ると1秒間だけ回る。`0` と改行で停止 |
| `rc-drive` | ラジコンの手動走行と、Jetsonからの地点指定走行 |

ESP32-S3のUSB–UART端子を使います。115200 baudで `RC:` の6値と `STATE`、`GATE` を確認できます。`MOTOR_PWM` はPWM指令を示します。

地点指定走行では、ラジコンが中立で `STATE=ARMED`、`GATE=READY` のときに `NAV ARM` を受け付けます。Jetsonからの指令が途切れた場合はESP32側でモーター出力を停止します。受信異常、制御周期の遅れ、PWM異常も停止条件です。

## PCで再現できるテスト

C++17対応のg++がある環境で、プロジェクトのルートから実行します。車輪の計算、6チャンネルの読み取り、通信断・再接続、非常停止、CH4の再許可、誤入力、出力上限と反転の処理を確認します。

```powershell
g++ -std=c++17 -Wall -Wextra -Werror -I include tests/control_tests.cpp -o "$env:TEMP\toilet-rover-tests.exe"
& "$env:TEMP\toilet-rover-tests.exe"
pio run -e esp32-s3-devkitc-1 -e wheel-test -e rc-drive
```
