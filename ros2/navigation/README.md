# 地図編集と地点指定走行

## 地図編集用

リポジトリのルートで実行し、表示された `http://127.0.0.1:8787` をブラウザで開きます。Python 3.10以上と PyYAML が必要です。Jetsonでも同じ画面を試せます。

    python ros2/navigation/edit_map.py --demo

「壁を描く」「通行可にする」「未確認にする」でセルを編集します。ノイズ点は周囲が通れることを確認してから「通行可にする」で消し、LiDARの高さで拾えない固定物は実寸に合わせて「壁を描く」で追加します。「編集した地図を保存」を押すと、編集内容が走行用の地図に保存されます。

地点を変更するときは右側で地点を選び、地図上で位置をクリックしてから、到着時の正面方向をクリックします。地図と地点は自動走行で使える形で保存されます。

### マッピング担当の地図を開く

保存した `map.yaml` と `map.pgm` を同じ場所に置き、実際の `map.yaml` のパスを渡します。ROS 2のtrinary形式の8ビットPGMに対応します。

    python3 ros2/navigation/edit_map.py --map /path/to/maps/map_01/map.yaml

元の地図は保存したまま、編集済みの `map.yaml`・PGMと `stations.json` を既定で `~/.toilet-robot-navigation/地図ごとのID/` に保存します。編集済み地図のパスは編集画面の上部と端末に表示されます。別のPCで走行用を起動するときは、編集済み地図のフォルダごとJetsonにコピーしてください。縮尺と座標原点は元の地図を使います。

## 地点指定走行用

`--map` に編集画面に表示された**保存済み**の `map.yaml` を指定します。地図と地点は起動時に読み込まれます。編集後の内容を反映するには、走行用を終了して起動し直します。

    python ros2/navigation/drive.py --map "/path/to/saved/map.yaml"

表示された `http://127.0.0.1:8788` をブラウザで開き、登録済みの地点を押して経路を確認します。このコマンドでは画面上で経路を確認できます。Jetsonで車輪を制御する場合は以下の実機モードを使います。

### Jetsonで実機を確認する

ROS 2 Jazzyの環境と、ビルド済みの `toilet_robot_mapping`、`sllidar_ros2`、`rf2o_laser_odometry` を読み込みます。Navigation2（NavFn、DWB、AMCL、Collision Monitorを含む）、`python3-yaml`、`python3-serial` が必要です。ESP32には同じ版のファームウェアを `floor-trial` タスクで書き込みます。

    source /opt/ros/jazzy/setup.bash
    source ~/toilet_robot_ros2/install/setup.bash

マッピングや壁沿い試験を終了してLiDAR・ESP32のシリアルポートを空け、編集用が保存した `map.yaml` を指定します。実機の外形、80% PWMで測った前進・横・旋回の速度、車体外形からの停止余裕を入力します。停止余裕には検出・通信・制動の間に進む距離を含めます。

    read -r -p '車体長さ(m) 幅(m) 80%時の前進(m/s) 横(m/s) 旋回(rad/s) 停止余裕(m): ' length width forward sideways turn margin
    python3 ros2/navigation/drive.py --map /path/to/saved/map.yaml --live \
      --length "$length" --width "$width" --max-forward "$forward" --max-sideways "$sideways" \
      --max-turn "$turn" --stop-margin "$margin"

初回は車輪を浮かせて停止指令を確認します。床上では機体をステーションの位置・向きに合わせ、「ステーションに置いた機体の位置を設定」を押します。走行前は手動コントローラーを中立、CH5をOFFにします。待機中になったら行き先を選びます。USBポート名が変わった場合は `--lidar` と `--serial` で指定できます。マッピングで確認した180°の向き補正を使います。

実機モードの起動中は同じ地図と地点の保存がロックされます。変更するときは走行用を終了し、編集用で保存してから走行用を起動し直します。再起動後はステーションで初期位置を設定してください。ROS 2のログは編集済み地図の隣の `navigation.log` にあります。

ブラウザはJetson上の `http://127.0.0.1:8788` を開きます。Windowsのブラウザから直接使う場合は、SSHが利用できるJetsonに対し、PuTTYの **Connection → SSH → Tunnels** で Source port を `8788`、Destination を `127.0.0.1:8788` に指定して接続します。その状態で、Windowsのブラウザから同じURLを開きます。

### 試作の速度と停止

- Nav2の指令に比例して最大80% PWMを出します。低い出力で動かない場合は、実測した最小PWMを `--min-pwm 0.8` のように指定できます。最小PWMが高いほど、到着位置での停止余裕が必要です。
- 後方120°を除外しているため、ナビゲーションとESP32の両方で自動後退を制限しています。
- 障害物、自己位置・スキャン・速度指令の途絶、ブラウザとの通信断で目標を取り消して停止します。ラジコン入力が入るとESP32が自動走行を解除します。ブラウザの画面は走行中も開いたままにします。
- 試作の到着許容値は位置0.18 m、向き0.20 radです。実際の到着精度と停止距離は実機で確認します。

## ソフトウェアのテスト

リポジトリのルートでESP32の受信処理をテストできます。

    g++ -std=c++17 -I include ros2/navigation/tests/navigation_serial.cpp -o navigation_serial_test
    ./navigation_serial_test

編集画面と走行画面の操作の独立、地図保存・復元、障害物を避ける試験経路、座標変換、編集済み地図の参照とUSB指令の変換を確認します。

    cd ros2/navigation
    python -B -m unittest discover -s tests
