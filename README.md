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

この機体のLiDARの取り付け位置・ロール・ピッチは0に固定し、ROS 2ドライバーの角度を車体座標に合わせるためヨーを180°（π rad）補正しています。RViz2の固定フレームを `base_link` にすると、正面の測距点は `/scan` に残り、後方120°は除外されます。LiDARのポートを変更するときは、起動コマンドの末尾にデバイスパスを指定できます。

JetsonのROS 2 JazzyでLiDARのスキャンから地図を作ります。地図作成中の機体は手押しまたはラジコンで動かします。[起動と地図保存の手順](https://github.com/emperorMiffy/toilet_robot_ros2/blob/345bdae56e2be6a080c18330eead0408ee4d2e50/README.md)

## 地図編集と地点指定ナビゲーション

地図編集用の `edit_map.py` で壁・通行可・未確認セルを編集し、ステーション・地点A・地点Bを登録します。走行用の `drive.py` は保存済みの地図と地点を読み込みます。経路のプレビューとJetson・Nav2・ESP32を使った実機試作の手順は [ナビゲーションのREADME](ros2/navigation/README.md) にあります。

## 操作と配線

DS-600はミキシングOFFにします。液晶に①も②も表示されない状態です。

| F-06A | ESP32 | 用途 |
| --- | --- | --- |
| CH1 | GPIO4 | CH6を離すと横移動、押している間は左右旋回 |
| CH2 | GPIO5 | 前後移動と通信断の判定 |
| CH3 | GPIO6 | 手動速度切り替え。OFFでは同じ操作の高速時PWMの80%。前後・横の上限はOFFで14.4%、ONで18%。旋回はOFFで64%、ONで80% |
| CH4 | GPIO7 | 走行許可。OFFで全輪停止 |
| CH5 | GPIO8 | 予備。受信値はログで確認できる |
| CH6 | GPIO9 | 押している間、CH1を左右旋回に切り替える |

CH3・CH4は押すたびにON／OFFが切り替わります。CH6を押しながらCH1を左に倒すと左旋回、右に倒すと右旋回の指令になります。CH6を離したときは旋回指令を解除します。CH1が倒れたままなら、いったん中央に戻してから左右の操作を再開します。CH2は前後移動を担当します。

CH6の信号線は、F-06AのCH6のSから2枚目の変換基板のHV2、そのLV2からGPIO9へ接続します。

非常停止のフィードバックはGPIO21です。モーター電源の遮断器に連動する無電圧補助接点が通常運転時にGPIO21とGNDを閉じ、遮断・断線時に開く構成を想定しています。モーター電源の物理遮断はESP32を介さず作動させます。GPIO21にはモーター電源を接続しません。

## PlatformIO

| 環境 | 動作 |
| --- | --- |
| `esp32-s3-devkitc-1` | 既定。受信ログを表示し、PWMを生成しない |
| `wheel-test` | 許可後にシリアルで `1`（FL）、`2`（FR）、`3`（RL）、`4`（RR）のいずれか1文字を改行付きで送ると1秒間だけ回る。`0` と改行で停止 |
| `rc-drive` | 実車の配置から計算して走行。受信・非常停止・車輪配置の確認が必要 |

シリアルモニターは115200 baudです。`RC:` の6値はCH1〜CH6、`STATE` は受信・走行許可の状態、`GATE` は出力条件、`MOTOR_PWM` はPWMの指令状態です。回転や出力端子を測った値は表示していません。`INPUT`・`CH`・`US`・`AGE_US` で受信異常を確認できます。`PEAK_LOOP_US` は表示区間の最大制御周期です。

`HORIZONTAL` はCH1の操作を表示します。`LATERAL` は横移動、`ROTATION` は旋回、`CENTER_REQUIRED` はCH1を中央に戻すまで左右操作が保留されている状態です。

走行許可は、前後・左右が中立でCH6を離した状態で、CH4の安定したOFFからONへ切り替えた場合に成立します。入力異常、非常停止、制御の遅延後は再びこの操作が必要です。車輪テストも同じ停止条件を使います。

## 実機で確定する設定

- `RC_CHANNELS_VERIFIED` は、CH1〜CH4・CH6が独立して届き、CH6を離すとOFFに戻り、CH4で停止できることを確かめてから有効にします。反転が必要ならCH1_AXIS・CH2_AXISのreversedを調整します。
- `RC_FAILSAFE_VERIFIED` は、通常操作のCH2全域と送信機OFF時の値を実測し、停止と再接続時の再始動防止を確認してから有効にします。現行の候補は通信断950〜1050 µs、通常1080〜1920 µsです。区別できない場合は通信断を通知できる受信方式が必要です。
- `ESTOP_VERIFIED` は、遮断器でモーター電源が切れ、GPIO21が開き、解除だけでは再始動しないことと断線時の停止を確認してから有効にします。電源投入やリセット前後のPWM入力も確認します。既存のタスクウォッチドッグを使い、制御周期の大幅な遅れでも走行許可を取り消します。
- `WHEEL_LAYOUT_VERIFIED` は、各輪のx・y・駆動方向と回転の正逆を設定し、車輪を浮かせて確認したあとに有効にします。床上では低速で方向を照合します。逆転時のゼロ保持は初期値100 msです。車輪の挙動・12V電源の回生時の電圧を確認して値を詰めます。
- 現在のボード定義は8 MBの標準設定です。メモリ設定を拡張する場合は、実装モジュールのフラッシュとPSRAMを実測してボード定義を合わせます。

## PCで再現できるテスト

C++17対応のg++がある環境で、プロジェクトのルートから実行します。車輪の計算、6チャンネルの読み取り、通信断・再接続、非常停止、CH4の再許可、誤入力、出力上限と反転の処理を確認します。

```powershell
g++ -std=c++17 -Wall -Wextra -Werror -I include tests/control_tests.cpp -o "$env:TEMP\toilet-rover-tests.exe"
& "$env:TEMP\toilet-rover-tests.exe"
pio run -e esp32-s3-devkitc-1 -e wheel-test -e rc-drive
```
