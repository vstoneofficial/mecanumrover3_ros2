# メカナムローバー ROS 2 Jazzyパッケージ

<p align="center">
  <img src="./images/mecanum3.png" width="600" />
</p>

メカナムローバーVer.3.0とメカナムローバーG120AをROS 2で利用するためのパッケージです。
実機との通信、オドメトリーの出力、RVizでのモデル表示、遠隔操作、
SLAMによる地図作成、Nav2によるナビゲーションに対応します。前後・左右の移動と旋回を組み合わせて走行できます。
製品の接続・設定・ファームウェアの書き込みは、ご購入時に提供する取扱説明書を参照してください。

## 対応環境

| 項目 | 対応内容 |
| --- | --- |
| OS / ROS | Ubuntu 24.04 / ROS 2 Jazzy |
| ロボット | メカナムローバーVer.3.0（`mecanum3`）、メカナムローバーG120A（`g120a`） |
| ファームウェア | 両機種とも30.8.0以上のROS 2 Jazzy用 |
| 通信 | micro-ROS Agent経由のUSBシリアル or Wi-Fi接続 |

ROS 2 Humbleで使用する場合は、[humbleブランチ](https://github.com/vstoneofficial/mecanumrover3_ros2/tree/humble)を参照してください。

## 環境セットアップ

PCの環境構築、ROS 2・依存パッケージの導入、本パッケージの取得・ビルドについては、
製品の取扱説明書を参照してください。
取扱説明書に従ってセットアップを完了してから、以下の使用手順を実行してください。

## 実機の基本起動

取扱説明書に従ってロボットとPCを接続し、各コマンドを別のターミナルで実行します。
シリアルポート名は実際の接続先に合わせてください。

micro-ROS Agentを起動します。

```bash
source ~/microros_ws/install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent serial \
  --dev /dev/ttyUSB0 --baudrate 921600 -v4
```

Wi-Fiで接続する場合は、次のコマンドを使用します。

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

モデル表示とオドメトリーの出力を開始します。

```bash
source ~/ros2_ws/install/local_setup.bash
ros2 launch mecanumrover3_bringup robot.launch.py
```

`rover`の既定値は`mecanum3`です。G120Aを使用する場合は次のように指定します。

```bash
ros2 launch mecanumrover3_bringup robot.launch.py rover:=g120a
```

通信が成立すると`odom`と`odom → base_footprint`のTFを出力し、
RVizでモデルの位置・向きに反映します。出力は別のターミナルで確認できます。

```bash
source ~/ros2_ws/install/local_setup.bash
ros2 topic echo /odom
```

トピックが表示されない場合は、PCの`ROS_DOMAIN_ID`とファームウェアのドメインID（既定値は0）が
一致していることを確認してください。

## トピック

| トピック | 型 | 向き | 内容 |
| --- | --- | --- | --- |
| `rover_twist` | `geometry_msgs/Twist` | PC → ロボット | 速度指令。`linear.x`（前後）、`linear.y`（左右）、`angular.z`（旋回） |
| `rover_twist_stamped` | `geometry_msgs/TwistStamped` | ロボット → PC | 測定した速度 |
| `rover_pos_stamped` | `geometry_msgs/PoseStamped` | ロボット → PC | 積算した位置・向き |
| `rover_encoder_stamped` | `vs_rdrover_interfaces/EncoderStamped` | ロボット → PC | エンコーダー値（左前、右前、左後、右後） |
| `rover_sensor` | `std_msgs/Int16MultiArray` | ロボット → PC | デジタル入力、電源電圧 [mV] |
| `odom` | `nav_msgs/Odometry` | PC内 | `pub_odom`が出力するオドメトリー |

ロボットが送信するトピックのQoSはBest Effort、送信周期は25 Hzです。
Humble版で使用していた`rover_odo`は使用しません。

## 遠隔操作

周囲の安全を確認してから操作してください。
次のノードはいずれも`rover_twist`へ速度指令を送信します。同時に複数を起動しないでください。

### キーボード

```bash
source ~/ros2_ws/install/local_setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=rover_twist -p stamped:=false
```

Shiftキーを押しながら操作すると左右に移動します。操作キーは端末に表示される案内を参照してください。

### マウス

```bash
source ~/ros2_ws/install/local_setup.bash
ros2 launch mecanumrover3_bringup mouse_teleop.launch.py
```

### PCに接続したゲームパッド

```bash
source ~/ros2_ws/install/local_setup.bash
ros2 launch mecanumrover3_bringup rover_gamepad.launch.py
```

| 操作 | 動作 |
| --- | --- |
| 十字キー 上下 / 左右 | 前後に移動（0.3 m/s） / 左右に移動（0.3 m/s） |
| △ / × | 前進 / 後退（0.1 m/s） |
| □ / ○ | 左旋回 / 右旋回（0.5 rad/s） |
| L1・R1・L2・R2のいずれか + 左スティック | 前後・左右に移動 |
| L1・R1・L2・R2のいずれか + 右スティック | 前後に移動・旋回 |

スティックの最高速度は、押すボタンで変わります。

| ボタン | 前後・左右 [m/s] | 旋回 [rad/s] |
| --- | --- | --- |
| R1 | 0.5 | 1.04 |
| L1 | 0.8 | 1.57 |
| R2 | 1.0 | 2.10 |
| L2 | 1.5 | 2.50 |

ゲームパッドの種類によってボタン・軸の番号が異なる場合があります。初めて使用するときは、
車輪を浮かせた状態で動作を確認してください。
このノードは操作していない間も停止指令を送信します。Nav2を使用するときは終了してください。

## SLAM

本パッケージのSLAM機能はSLAM Toolboxを使用します。
`slam.launch.py`は非同期モード、`slam_sync.launch.py`は同期モードを起動します。
以下はLRFオプションTG30を使用する例です。各コマンドは別のターミナルで実行してください。

### TG30の準備

取扱説明書に従い、YDLidar SDK、LiDARドライバー、SLAM Toolboxのセットアップを完了してください。
LiDARの取り付け位置・向きは、[モデルのREADME](https://github.com/vstoneofficial/mecanumrover_description/tree/jazzy)を参照して、
使用する機種のTG30オプションを有効にしてください。

[TG30.yaml](./mecanumrover3_bringup/params/TG30.yaml)のポートの既定値は`/dev/ttyUSB0`です。
micro-ROS Agentが同じポートを使用している場合は、以下の例のように`lidar_port`でTG30のポートを指定してください。

### 地図を作成する

1. 「実機の基本起動」の手順でmicro-ROS Agentを起動します。
   `robot.launch.py`が起動している場合は、その端末でCtrl+Cを押して終了します。

2. モデル表示、オドメトリー出力、LiDARをまとめて起動します。G120Aでは`rover:=g120a`を指定します。

   ```bash
   source ~/ros2_ws/install/local_setup.bash
   ros2 launch mecanumrover3_bringup nav_robot.launch.py \
     rover:=mecanum3 lidar_port:=/dev/ttyUSB1
   ```

3. 新しいターミナルでSLAMを起動します。

   ```bash
   source ~/ros2_ws/install/local_setup.bash
   ros2 launch mecanumrover3_navigation slam.launch.py use_sim_time:=false
   ```

4. 付属のVS-C3無線コントローラ、または「遠隔操作」の手順でロボットを動かし、
   RVizで周囲の形状が地図に反映されることを確認しながら走行します。

SLAMの設定は[mapper_params_online_async.yaml](./mecanumrover3_navigation/config/mapper_params_online_async.yaml)にあります。
設定を別ファイルで管理する場合は、SLAMの起動コマンドに
`slam_params_file:=/absolute/path/to/slam_params.yaml`を追加します。

### 作成した地図を保存する

SLAMが起動している間に、別のターミナルで地図を保存します。

```bash
source ~/ros2_ws/install/local_setup.bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/ros2_ws/src/mecanumrover3_ros2/mecanumrover3_navigation/maps/my_map
```

保存に成功すると、`my_map.yaml`と`my_map.pgm`が作成されます。
地図を移動・コピーする場合は、この2ファイルを同じフォルダーに置いてください。
保存後にNav2へ切り替える場合は、ロボットを停止させ、SLAMと遠隔操作の端末をCtrl+Cで終了します。

## Nav2を使用したナビゲーション

micro-ROS Agentと`nav_robot.launch.py`を起動した状態で、新しいターミナルからNav2を起動します。
`map:=`には地図YAMLのフルパスを指定します。省略すると付属のサンプル地図を使用します。

```bash
source ~/ros2_ws/install/local_setup.bash
ros2 launch mecanumrover3_navigation navigation.launch.py \
  rover:=mecanum3 \
  map:=$HOME/ros2_ws/src/mecanumrover3_ros2/mecanumrover3_navigation/maps/my_map.yaml \
  use_sim_time:=false
```

G120Aでは`rover:=g120a`に変更します。

1. ツールバーの「2D Pose Estimate」を選択し、地図上でロボットの現在位置から向きの方向へドラッグします。
   LiDARの計測点が地図の壁などに重なることを確認してください。
2. 「Navigation 2」パネルでNav2の起動状態を確認し、
   ツールバーの「Nav2 Goal」で目標位置と到着時の向きをドラッグして指定します。
3. 移動を取り消す場合は「Navigation 2」パネルの「Cancel」を使用します。

Nav2を使用するときは、遠隔操作など`rover_twist`へ別の速度指令を送信するノードを終了しておいてください。

### 設定を調整する

| 機種 | 設定ファイル | 図面上の外形（全長 × 全幅） |
| --- | --- | --- |
| メカナムローバーVer.3.0 | [mecanum3_nav2_params.yaml](./mecanumrover3_navigation/config/mecanum3_nav2_params.yaml) | 392 × 322.8 mm |
| メカナムローバーG120A | [g120a_nav2_params.yaml](./mecanumrover3_navigation/config/g120a_nav2_params.yaml) | 603 × 446 mm |

バンパーなど、外形より大きい装備を付ける場合は、`local_costmap`と`global_costmap`の`footprint`を両方とも広げてください。
`inflation_radius`は、車体の中心から`footprint`の角までの距離以上にします。速度・加速度や障害物検出の設定も使用環境に合わせて調整してください。
別の設定ファイルを使用する場合は、`params_file:=/absolute/path/to/nav2_params.yaml`を追加します。

## シミュレーション

Gazebo Harmonicでのシミュレーションは、モデルのパッケージ`mecanumrover_description`が提供しています。
手順は[モデルのREADME](https://github.com/vstoneofficial/mecanumrover_description/tree/jazzy)を参照してください。

## パッケージ

| パッケージ | 用途 |
| --- | --- |
| `mecanumrover3_bringup` | 実機の基本起動、オドメトリー変換、遠隔操作 |
| `mecanumrover_description` | ロボットモデル |
| `mecanumrover3_navigation` | SLAM・Nav2の設定とlaunch |
| `mecanumrover3` | メタパッケージ |

## ライセンス

[Apache License 2.0](./LICENSE)
