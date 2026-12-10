# 地図編集と地点指定走行

## Ubuntuのランチャーを作る

リポジトリのルートで実行します。ファイル選択には Ubuntu の Zenity を使います。`zenity` が未インストールの場合は `sudo apt install zenity` で入れます。

    python3 ros2/navigation/launchers.py install \
      --length 0.60 --width 0.60

Ubuntuのアプリ一覧に「地図編集」と「地点指定走行」が追加されます。デスクトップフォルダが有効なら、同じランチャーがデスクトップにも置かれます。デスクトップのアイコンが起動を求める場合は右クリックで「起動を許可」を選びます。

アイコンをクリックするたびにファイル選択が開きます。「地図編集」では元の地図のYAMLか編集済みの `map.yaml` を選べます。「地点指定走行」では編集用で保存した `map.yaml` を選びます。選択後、プログラムが立ち上がるとブラウザが開きます。

既定の保存先に地図がある場合、ファイル選択は最新の `map.yaml` があるフォルダから始まります。ホームから `.toilet-robot-navigation` を探すときは `Ctrl+H` で隠しフォルダを表示できます。

走行用はROS環境を読み込み、速度計測の保存ファイルがない場合に初回計測を案内します。地点を選ぶときは、ブラウザで機体の初期位置を設定してから操作します。終了はランチャーが開いた端末で `Ctrl+C` を押します。走行用と速度計測は同時に起動できません。走行用が起動すると、Nav2のログのパスを端末に表示します。

## 地図編集用

リポジトリのルートで実行し、表示された `http://127.0.0.1:8787` をブラウザで開きます。Python 3.10以上と PyYAML が必要です。Jetsonでも同じ画面を試せます。

    python ros2/navigation/edit_map.py --demo

「壁を描く」「通行可にする」「未確認にする」でセルを編集します。ノイズ点は周囲が通れることを確認してから「通行可にする」で消し、LiDARの高さで拾えない固定物は実寸に合わせて「壁を描く」で追加します。「編集した地図を保存」を押すと、編集内容が走行用の地図に保存されます。

地点を変更するときは右側で地点を選び、地図上で位置をクリックしてから、到着時の正面方向をクリックします。地図と地点は自動走行で使える形で保存されます。

### マッピング担当の地図を開く

保存した `map.yaml` と `map.pgm` を同じ場所に置き、実際の `map.yaml` のパスを渡します。ROS 2のtrinary形式の8ビットPGMに対応します。

    python3 ros2/navigation/edit_map.py --map /path/to/maps/map_01/map.yaml

元の地図は保存したまま、編集済みの `map.yaml`・PGMと `stations.json` を既定で `~/.toilet-robot-navigation/地図ごとのID/` に保存します。編集済み地図のパスは編集画面の上部と端末に表示されます。別のPCで走行用を起動するときは、編集済み地図のフォルダごとJetsonにコピーしてください。縮尺と座標原点は元の地図を使います。

Jetsonで新しく地図を作るときは、リポジトリのルートで `bash ros2/start_mapping.sh` を実行します。地図作成と地点指定走行は同じフィルターを使い、機体の後方150°を除外します。マッピングを起動した端末で Enter を押すと地図を保存し、`q` と Enter で終了します。

### 保存済みの地図を再編集する

走行用を終了し、地図編集画面に表示されていた保存済みの `map.yaml` を `--saved` に指定します。地図と登録した地点は同じ保存先から開き、編集後もその保存先を使います。

    python3 ros2/navigation/edit_map.py --saved /path/to/saved/map.yaml

## Jetsonで地点指定走行を起動する

ROS 2 Jazzyの環境と、ビルド済みの `toilet_robot_mapping`、`sllidar_ros2`、`rf2o_laser_odometry` を読み込みます。Navigation2（NavFn、DWB、AMCL、Collision Monitorを含む）、`python3-yaml`、`python3-serial` が必要です。ESP32にはリポジトリの `NAV ARM` に対応したファームウェアを使います。VS Codeでリポジトリのルートを開き、PlatformIOの「PROJECT TASKS → rc-drive → General → Upload」で書き込みます。

    source /opt/ros/jazzy/setup.bash
    source ~/toilet_robot_ros2/install/setup.bash

マッピングや壁沿い試験を終了してLiDAR・ESP32のシリアルポートを空けます。最初に、手動操作を80%に合わせて速度を計測します。

    python3 ros2/navigation/calibrate.py

計測プログラムはLiDARのオドメトリを読み取ります。各案内で Enter を押し、手動で前進・横移動・旋回を順に行います。結果は `~/.toilet-robot-navigation/speeds.json` に保存されます。以降は保存された速度が自動で読み込まれます。走行条件が変わったときは計測をやり直してください。

編集用が保存した `map.yaml` を指定します。次のコマンドは経路計算に車体0.60 m四方を使います。障害物を検出して停止指令を出す範囲は、LiDARから前10 cm、後ろ40 cm、左10 cm、右40 cmです。変更する場合は `nav_config.py` の `STOP_ZONE_POINTS` を編集し、走行用を起動し直します。

    read -r -p '保存済み地図のパス: ' saved_map
    python3 ros2/navigation/drive.py --map "$saved_map" \
      --length 0.60 --width 0.60

初回は車輪を浮かせて停止指令を確認します。床上では機体をステーションの位置・向きに合わせ、「初期位置待ち」の表示が出たら「ステーションに置いた機体の位置を設定」を押します。自己位置が得られると経路計画を起動します。手動コントローラーを中立、CH5をOFFにし、「待機中」になったら行き先を選びます。USBポート名が変わった場合は `--lidar` と `--serial` で指定できます。マッピングで確認した180°の向き補正を使います。

「LiDAR ライブ」には、機体を中心に半径4 m以内の測距点が表示されます。上が機体の前です。青は走行に使う測距点、紫は後方150°のため除外している測距点です。地図上の自己位置が得られると、同じ色で地図にも測距点を重ねます。測距データが途切れると直前の点は消えます。

走行用の起動中は同じ地図と地点の保存がロックされます。変更するときは走行用を終了し、編集用で保存してから走行用を起動し直します。再起動後はステーションで初期位置を設定してください。ROS 2のログは編集済み地図の隣の `navigation.log` にあります。

ブラウザはJetson上の `http://127.0.0.1:8788` を開きます。Windowsのブラウザから直接使う場合は、SSHが利用できるJetsonに対し、PuTTYの **Connection → SSH → Tunnels** で Source port を `8788`、Destination を `127.0.0.1:8788` に指定して接続します。その状態で、Windowsのブラウザから同じURLを開きます。

### ESP32の発進許可を確認する

走行用を終了し、手動コントローラーを中立にして次を実行します。USBの `PING` と `NAV ARM` の応答を表示し、最後に発進許可を解除します。

    python3 ros2/navigation/check_esp32.py

`PONG` が返って `NAV ARM` に応答がない場合は、ESP32に書き込んだファームウェアの対応を確認します。`AUTO DENIED` の場合は、同時に表示されるRCログの `STATE` と `GATE` を確認します。

### 試作の速度と停止

- Nav2の指令に比例して最大80% PWMを出します。低い出力で動かない場合は、実測した最小PWMを `--min-pwm 0.8` のように指定できます。最小PWMが高いほど、到着位置での停止余裕が必要です。
- 後方150°を除外しているため、ナビゲーションとESP32の両方で自動後退を制限しています。
- 障害物、自己位置・スキャン・速度指令の途絶、ブラウザとの通信断で目標を取り消して停止します。障害物を取り除いて「待機中」に戻ったら、行き先を選び直します。ラジコン入力が入るとESP32が自動走行を解除します。ブラウザの画面は走行中も開いたままにします。
- 試作の到着許容値は位置0.18 m、向き0.20 radです。実際の到着精度と停止距離は実機で確認します。

## ソフトウェアのテスト

リポジトリのルートでESP32の受信処理をテストできます。

    g++ -std=c++17 -I include ros2/navigation/tests/navigation_serial.cpp -o navigation_serial_test
    ./navigation_serial_test

編集画面と走行画面の操作の独立、地図保存・復元、走行用の起動と地点・停止指令の受け渡し、座標変換、編集済み地図の参照とUSB指令の変換を確認します。

    cd ros2/navigation
    python -B -m unittest discover -s tests
