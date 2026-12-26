# Dracomancer

## 日本語

### 概要

- 多リンク飛行ロボット DRAGON を遠隔操作するための両腕型操作インタフェース。
- 各腕は XM430-W350-R サーボ 7 軸。1 つの Spinal の 2 つの UART（RS485）で両腕の関節角の計測とトルク出力を行う。
- 操作者の腕形状を DRAGON の形状へ写像し、可行性判定による形状ゲートを備える。左右のスティックで位置・姿勢を操作する。通常モードでは既定で Spinal の IMU を使い、操作者の体のひねりに DRAGON の yaw が追従する。
- RViz プレビューと Gazebo シミュレーションに対応。標準名前空間は `/dracomancer`。制御理論は修士論文を正本とする。

### ディレクトリ構成

| 場所 | 内容 |
| --- | --- |
| `urdf/` | SolidWorks の 0 rad 構成に基づく URDF（参照用）と、表示・Gazebo で使う Xacro。全関節 0 rad で両腕を真下に下ろし、手首（ID 6・16）は 90° 曲げて水平、手先（ID 7・17）は地面と平行 |
| `meshes/` | 各リンクのローカル座標で出力した STL。基部、左右共用の腕部品、左右別の手首部品 |
| `config/model/` | 関節定義、CAD 情報、関節対応表 |
| `config/device/` | 実機設定（`hardware.yaml`、サーボ ID と校正値）、Spinal 通信と校正ファイルの指定（`bridge.yaml`）、グリッパの操作軸（`gripper.yaml`） |
| `config/control/` | 形状写像・操作の設定（`shape.yaml`）、DRAGON 依存の可行性・安全閾値（`safety.yaml`） |
| `config/simulation/` | Gazebo のコントローラ設定 |
| `config/visualization/` | RViz・PlotJuggler の表示設定 |
| `launch/` | 起動ファイル（機器側の `bringup`、力覚テストの `haptics`、操作一式の `teleop`、形状写像の `shape`、スティック操作の `pose`、地上デモの `shape_demo`、別 PC 表示の `view`）と起動構成図 `system.svg` |
| `src/device/` | Spinal 直結制御、計測プレビュー、サーボ監視、ジョイスティック入力・校正の C++ ノード |
| `src/control/` | 出力排他と角速度制限の C++ 基礎機能 |
| `src/feasibility/` | 候補形状の可行性を評価する ROS サービス |
| `src/safety/` | 力・トルク余裕のフィルタと監視 |
| `src/kinematics/` | 順運動学・中心線の標本化・形状写像の求解など計算負荷の大きい処理（pybind11 拡張 `retarget._kernel`） |
| `src/simulation/` | viewer／Gazebo の関節制御と壁接触プラグイン |
| `scripts/device/` | 関節操作 GUI、中心線表示、左右スティックの表示と校正 |
| `scripts/teleop/` | DRAGON の関節角・位置・姿勢の操作 |
| `scripts/simulation/` | 力覚テスト画面（`haptics.py`）、地上デモの軌道、フラフープの RViz 表示と接触ログ |
| `scripts/retarget/` | 写像の共通 Python モジュール（URDF 読み込み・設定検証・関節写像・接触入力・回転変換） |
| `srv/` | 形状可行性とジョイスティック校正のサービス定義 |
| `figures/scripts/` | オフラインの作図と `launch/system.svg` の生成。`panel_video.py` は中心線付き4画面動画（1姿勢2秒）と形状誤差 CSV を生成。`--poses 234 648 400` で `static.npz` の指定行（1始まり）を設定中の N で描画し、姿勢間は表示用に補間。`--flight flight.csv` で飛行中の計測値を使用 |
| `figures/scripts/replay_samples.py` | `--static 500` で両腕の校正済み ROM から各シード500姿勢を独立に生成し、順運動学による形状比較で最小 N を選定。`--selection <結果ディレクトリ>/selection.csv --samples 20` で N=20 の飛行用指令列を台形則で生成（省略時は合格した最小 N）。収束を待たず10 Hzで最新入力に切り替え、`--wait-for-settle` で従来の収束待ちを再現。`runs.csv` を指令bagと一緒に保存する。`--hands 500` で片腕・両腕の静止姿勢、30 秒保持、連続動作について手先の重みを比較し、`hands.csv` に保存。Gazebo は起動しない |
| `figures/scripts/hover_replay.py` | 隔離した Gazebo で両腕の指令を再生。`--samples` で記録済みの N、`--run` で入力系列番号（1始まり）を選択。HOVER 解除または重心高度 0.30 m 未満で中断 |
| `figures/scripts/hover_report.py` | FullVectoring 試験に従い、HOVER 中の水平・高度・Yaw の PID 誤差がそれぞれ 0.10 m・0.10 m・0.10 rad のいずれかを超えた時点で不合格。重心高度 0.30 m 未満は墜落として別に記録。制御余裕は計測値がある場合のみ表示 |
| `figures/scripts/hover_study.py` | `hover_study.py <結果ディレクトリ>` で `runs.csv` と各 `seed番号/flight.bag`（抽出済みなら `telemetry.npz`）を集計。従来のPID・飛行判定に加え、ジンバルの1秒間の回転幅と角度・速度上限、重心の姿勢・位置振動を事後判定し、区間別の結果と逸脱時の姿勢を保存。`-o <新規ディレクトリ>` で過去のNPZを元の結果を残して再集計 |
| `figures/scripts/panel_video.py` | `panel_video.py <Phase 2結果ディレクトリ> --study` で各系列から代表例と誤差・傾斜のピークを含む5区間を抽出。各区間を入力変化1秒・保持1秒で再生。`--study --realtime` で同じ区間を保持時間も含めて等倍再生。元ログのPID最大誤差と判定値を表示し、`clips.csv` で動画と元区間を対応付ける |
| `figures/yyyyMMdd_HHmmss_名前_commitID/` | 保存対象の図・CSV・集計・録画 |
| `rosbags/` | ローカルの ROS bag 記録（Git 管理外） |

### 起動構成図

![起動構成図](launch/system.svg)

### 使い方

```bash
catkin build spinal dracomancer
source devel/setup.bash
```

シミュレーション:

```bash
# RViz と角度スライダ（Gazebo 上で操作する場合は backend:=gazebo）
roslaunch dracomancer bringup.launch
# 力覚テスト単独起動（静力学計算のみ、bringup 不要）
roslaunch dracomancer haptics.launch simulation:=true
# DRAGON の地上形状操作デモ
roslaunch dracomancer shape_demo.launch
# DRAGON の遠隔操作：DRAGON（ワールドは worldtype で選ぶ）、Dracomancer（viewer）、操作一式
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false
roslaunch dracomancer bringup.launch
roslaunch dracomancer teleop.launch simulation:=true enabled:=true
# フラフープのコースと RViz 表示
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=hula_hoop
rosrun dracomancer scenario.py hoops _world:=hula_hoop
# 三人称（TPS）視点
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false tps_mode:=true
roslaunch dracomancer teleop.launch sim:=true tps_mode:=true enabled:=true
```

- 力覚テストは左右の腕ごとに入力方式を選ぶ。`Hand wrench` では手先（`shape.yaml` の各腕の末端点）に作用する力とモーメントを world 座標（+X 右、+Y 前、+Z 上）で入力し、関節角（°）に応じたトルクを Jᵀw で計算する。`Servo torque` では各軸のトルクを数値またはバーのドラッグで指定する。
- 各軸の上限は `joints.yaml` の `max_torque`（既定 ±2 N·m）。超過時はバーを赤で表示する。`Zero all loads` で両腕の負荷をゼロにする。角度と制限後のトルクは変更時に `/dracomancer/haptics/joint_states` にのみ配信する。実機や Gazebo への指令は送らない。

実機:

```bash
# 読み取り専用プレビュー（Khadas）と、マスタ PC での Dracomancer・DRAGON の表示
roslaunch dracomancer bringup.launch backend:=preview   # Khadas
roslaunch dracomancer view.launch                       # マスタ PC
# 実機制御：機器側（Khadas）と操作一式
roslaunch dracomancer bringup.launch backend:=hardware config:=<校正済みYAML>
roslaunch dracomancer teleop.launch enabled:=true enable_feasibility_gate:=true
# 左スティックの初回校正（ブリッジ起動中）
rosrun dracomancer joystick --calibrate _js_raw_topic:=/dracomancer/joystick/raw/left _yaml_path:="$HOME/.ros/dracomancer-joystick-left.yaml"
```

- DRAGON の `bringup.launch` が `/dragon/is_simulation` を `true` にすると、実機の Dracomancer を使う場合も実験室の XYZ 位置制限を外す。実機 DRAGON や設定未取得時は既定の制限を維持する。Dracomancer 側の `sim` は入力機器の指定に使う。
- `worldtype:=hula_hoop` の Gazebo では既定で機体追従・最寄りの輪の正面・側面の3視点を表示する。単一画面に戻すには DRAGON 側に `multi_view:=false` を指定する。IMU yaw を使う場合は `tps_mode:=false` のままにする。
- 既定の `joystick_view:=false` では、右スティックの移動方向を右グリッパ基準から世界座標へ変換し、水平面（XY）に投影する。左スティックは左グリッパ基準で roll・pitch を操作する。形状や姿勢に応じた基準点の補正は継続する。
- 通常モードでは右押し込みで上昇（+Z）、左押し込みで下降（−Z）、同時押しで上下入力を 0 にする。上下速度の既定上限は 0.2 m/s。
- 正面を向いて `pose.launch` または `teleop.launch` を起動する。Spinal IMU（`/dracomancer/imu`、`spinal/Imu`）と DRAGON の重心姿勢（`/dragon/uav/cog/odom`）でそれぞれ最初に受信した有効な姿勢を基準にする。yaw 追従を無効にするには `enable_imu_yaw:=false` を指定する。
- IMU yaw 追従が有効な姿勢ノードは、操作者の鉛直軸周りの相対角を `/dracomancer/imu/yaw`（`std_msgs/Float64`、−π〜π rad、左回りが正）に配信する。角速度制限前の値で、HOVER 前や静止中も有効な IMU 入力ごとに更新する。
- HOVER 後の待機（既定 3 秒）が終わると、基準からの体の回転角を DRAGON の基準 yaw に加えて追従する（既定上限 0.3 rad/s）。IMU 途絶中は指令を保持する。通信復帰・操作再開時も直近の基準を使う。
- さらに旋回するには、通常モードで左右のスティックを同時に 1 秒以上押し込み、`/dracomancer/imu/yaw` が 0 になったら押したまま体を戻す。機体の yaw 指令はその間維持され、片方でも離すとその向きが新しい基準になる。操作と IMU yaw 追従が有効で、左右入力・IMU・重心姿勢を受信中に使用する。
- 実機飛行前に、地上で左右に回って静止し、Spinal の推定姿勢から求めた相対 yaw が左で正、右で負になり、正面で 0 付近に戻ることを確認する。静止後に符号が反転する場合は飛行操作に使わない。
- `tps_mode:=true` ではカメラが基準。左スティックで視点を回し、左押下で視点リセット、右押下で位置／姿勢操作を切り替える（押下はスティックを中央付近に戻したときだけ有効）。
- `teleop.launch` は既定で位置・姿勢・形状の操作が無効。位置・姿勢も使う場合は `enabled:=true` で起動し、起動後は `/dracomancer/enabled`（`std_msgs/Bool`）で一括切り替えする。
- 起動中の操作を有効にするには `rostopic pub -1 /dracomancer/enabled std_msgs/Bool 'data: true'` を実行する。無効にするには `true` を `false` に変える。
- `shape.launch` と `teleop.launch` は `enable_feasibility_gate:=true` で形状指令の可行性判定と現在の力・トルク余裕の監視を同時に有効にする。既定では両方とも無効。
- 監視ノードは外部の `/dragon/debug/fc_f_min` と `/dragon/debug/fc_t_min` を平滑化し、`/dracomancer/dragon_shape_safety_scale` に係数を配信する。形状制御はこの係数で減速・停止しない。
- 係数は両入力が揃う前と両方が 0.5 秒を超えて途絶えたときも既定で 1 になる。片方だけ途絶えると直前の値を使い続けるため、両入力の更新も確認する。
- `dual_shape` では操作者の右・前・上を DRAGON の機体座標系（`fc`）の +X・+Y・+Z に対応させる。床と平行な形状は XY 平面、胸の前に立てた輪は XZ 平面に対応する。
- `shape.yaml` の `shape.weights` は両端 3、内点 1。両腕では右手を link4 尾端、左手を link1 原点に合わせる。片腕では先頭が固定で末尾が手先。従来の台形則に戻すには両端を 0.5 にする。
- 実機駆動には、[実機設定](config/device/hardware.yaml)を `calibrated: true` にして校正値と電流・トルク上限を設定する。
- 本研究では、URDF の 0 rad を基準に符号をそろえたデバイス関節角を人体の関節角とみなし、装着誤差はモデル化しない。[関節対応](config/control/shape.yaml)では、ID 6・16 の負回転を尺屈、ID 7・17 の負回転を掌屈とする。実機の `joint` / `dual_joint` を有効にするには全体の校正が必要。
- サーボの監視と校正は rqt の `Plugins → aerial robot → Servo Monitor` で行う（Wayland では `QT_QPA_PLATFORM=xcb rqt`）。
- bringup はどの backend でも `/dracomancer` を使うため、1 つだけ起動する。記録は `rosbag record` で行う。

#### 左右スティックの表示と校正

- `pose.launch` と `teleop.launch` で **`joystick_view:=true` を指定すると、表示と同時にスティックの傾きによる上下移動も有効になる**。TPS でも既定は水平移動のみで、押し込みは視点リセットと操作切り替えに使う。
- `enabled:=true` で起動すると、左右の `/dracomancer/joystick/scaled/{right,left}` を個別に監視する。起動後 3 秒間有効な入力がない場合、または受信が 1 秒間途絶えた場合に、該当の側とトピック名を `ERROR` で表示する。ノードは終了せず、受信再開時に `INFO` を表示する。

```bash
rosrun dracomancer joystick_view.py   # リアルタイム（rosbag play でも可）
rosbag record -O sticks.bag /dracomancer/joystick/scaled/{left,right}
rosrun dracomancer joystick_view.py sticks.bag   # ROS マスタ不要。再生・一時停止、シーク、速度変更
```

- 校正済みの `sensor_msgs/Joy` を使用。名前空間を変える場合は表示コマンドに `--input-ns /別名` を追加する。
- 右が +X、前が +Y。斜め入力は円の外まで各軸の値を保つ。押し込み中は黄色の二重丸と `PRESSED` を表示する。
- 0.5 秒以上入力が途切れると `NO SIGNAL`、bag に記録のない側は `NOT RECORDED` と表示する。

**校正**（PC と Khadas は同じ ROS マスターに接続）

1. 操作ノードと bag 再生を停止する。Khadas で `roslaunch dracomancer bringup.launch backend:=preview publish_measured:=false` を起動し、PC で `rosrun dracomancer joystick_view.py` を実行する。GUI は操作指令を遮断しない。
2. スティックから手を離し、`Calibrate left` または `Calibrate right` を選び、2 秒間静止する。四方向の端まで倒して外周を一周する。
3. `Review` で新しい値を確認し、中央に戻して `Save and apply…` を選ぶ。確認すると `/dracomancer/joystick/raw/{left,right}/calibrate` 経由でデコーダ側の設定済み YAML に保存し、直ちに反映する。`Cancel` で破棄できる。

- 標準の Joystick2（軸 0、1、反転なし）用。校正中は生入力を使い、0.5 秒を超える途絶で中止する。bag ファイルの再生画面では校正不可。

#### Launch 引数

設定ファイルのパスはパッケージからの相対表記。

| 引数 | Launch | 既定値 | 用途 |
| --- | --- | --- | --- |
| `backend` | bringup | `viewer` | 機器側の構成（`viewer` / `gazebo` / `hardware` / `preview`） |
| `simulation` | haptics | `true` | 力覚テスト画面を起動。`false` では何も起動しない |
| `robot_ns` | bringup・shape・view | `dracomancer` | Dracomancer の名前空間 |
| `device_ns` | pose | `dracomancer` | Dracomancer の名前空間 |
| `target_ns` | shape | `dragon` | DRAGON の名前空間（pose では `robot_ns`） |
| `rviz` | bringup・shape_demo | bringup は `viewer`・`gazebo` で `true`、shape_demo は `true` | RViz の表示 |
| `centerline` | bringup・view | bringup は `rviz` と同じ、view は `true` | 写像に使う腕の中心線の表示 |
| `panel` | bringup | `true` | 関節角スライダとトルク操作の GUI（`preview` では起動しない） |
| `gui` | bringup・shape_demo | `true` | Gazebo の画面 |
| `mount_height` | bringup | `gazebo` は 1.0、ほかは 0.0 | 背中の中心の高さ [m] |
| `config` | bringup | `config/device/hardware.yaml` | 実機設定（サーボ ID・校正値） |
| `spinal_ns` | bringup | `/dracomancer` | Spinal のトピックの名前空間 |
| `connect_fc` | bringup | `true` | `hardware`・`preview` で Spinal ブリッジ・サーボ監視・ジョイスティック変換を起動 |
| `fc_serial_port` | bringup | `/dev/ttyUSB0` | Spinal のシリアルポート |
| `bridge_config` | bringup | `config/device/bridge.yaml` | 通信速度とジョイスティック校正 YAML の場所 |
| `both_arm` | bringup | `true` | `preview` で両腕を読む（`false` は右腕のみ） |
| `publish_measured` | bringup | `true` | `preview` の実測角を `measured_joint_states` に配信（`false` は表示のみ） |
| `simulation`・`sim` | shape・teleop | `false` | Dracomancer の入力が `viewer`・`gazebo` の場合は `true`。両方指定時は `simulation` を優先 |
| `mapping_mode` | shape・teleop・shape_demo | `dual_shape` | 腕から DRAGON への写像（`shape` / `joint` / `dual_shape` / `dual_joint`） |
| `shape_config` | shape・pose・teleop・shape_demo | `config/control/shape.yaml` | 写像と操作の設定 |
| `enabled` | shape | `false` | 起動時に形状操作を有効にする |
| `enable_feasibility_gate` | shape・teleop | `false` | 力・トルク余裕の監視を起動し、候補形状または速度制限後の指令で余裕が不足すると直前の指令を保持する |
| `only_hovering` | shape・teleop | `true` | HOVER 中だけ関節指令を出す。位置・姿勢操作の条件は変わらない |
| `anchor_mode` | pose | `mid` | 形状変化時に位置を保つ DRAGON の点（`mid` / `tail` / `none`） |
| `input_ns` | pose | `/dracomancer` | ジョイスティックと IMU の名前空間 |
| `calibrate_joysticks` | pose | `false` | ブリッジを使わない生入力から校正済み入力を配信 |
| `joystick_view` | pose・teleop | `false` | `false` は傾きによる並進を XY に限定。 `true` は入力表示と傾きによる Z 移動を有効化 |
| `enabled` | pose | `true` | 位置・姿勢操作を有効にする。`false` でも `anchor_mode` による位置補償は残る |
| `enabled` | teleop | `false` | 起動時に位置・姿勢・形状操作をまとめて有効にする。`false` でも両腕モードの位置補償は残る |
| `enable_imu_yaw` | pose・teleop | `true` | 通常モードで IMU による yaw 追従を有効にする。TPS では無効 |
| `tps_mode` | pose・teleop | `false` | 三人称視点（カメラ基準のスティックと三人称カメラ）。DRAGON の bringup の `tps_mode` と組み合わせる |
| `linear_speed`・`angular_speed` | pose | 空（設定値を使用） | 並進（上下を含む）[m/s]・回転（yaw を含む）[rad/s] の上限 |
| `motion` | shape_demo | `false` | デモの軌道（`false` 手動、`true`・`sine` 正弦波、`natural` 固定シード） |
| `geometry_only` | shape_demo | `false` | 可行性判定と余裕の監視を無効にして幾何写像だけを確認する |

## English

### Overview

- A dual-arm operator interface for teleoperating DRAGON, a multilinked aerial robot.
- Each arm has seven XM430-W350-R servos. One Spinal measures joint angles and outputs torque for both arms through two UARTs (RS485).
- It maps the operator's arm shape to DRAGON's shape, with a feasibility-based shape gate. The two sticks control position and attitude. In normal mode, DRAGON uses the Spinal IMU to follow the operator's torso rotation by default.
- It supports an RViz preview and Gazebo simulation. The default namespace is `/dracomancer`. The master's thesis is the reference for the control theory.

### Directory structure

| Path | Contents |
| --- | --- |
| `urdf/` | URDF (reference) and Xacro for display and Gazebo, based on the SolidWorks zero pose. At 0 rad, both arms hang straight down, the wrists (IDs 6, 16) are bent 90 degrees to horizontal, and the hands (IDs 7, 17) are parallel to the ground |
| `meshes/` | STL meshes in local link coordinates for the base, shared arm parts, and side-specific wrist parts |
| `config/model/` | Joint definitions, CAD data, and joint mapping table |
| `config/device/` | Hardware configuration (`hardware.yaml`, servo IDs and calibration), Spinal link and calibration file settings (`bridge.yaml`), and gripper stick axes (`gripper.yaml`) |
| `config/control/` | Shape mapping and teleoperation settings (`shape.yaml`), DRAGON-dependent feasibility and safety thresholds (`safety.yaml`) |
| `config/simulation/` | Gazebo controller settings |
| `config/visualization/` | RViz and PlotJuggler layouts |
| `launch/` | Launch files (`bringup` for the device, `haptics` for static tests, `teleop` for the control set, `shape` for shape mapping, `pose` for stick control, `shape_demo` for the ground demo, `view` for a remote display) and the launch diagram `system.svg` |
| `src/device/` | C++ nodes for direct Spinal control, measurement preview, servo monitoring, and joystick input and calibration |
| `src/control/` | C++ core: output ownership and joint rate limits |
| `src/feasibility/` | ROS service that evaluates the feasibility of candidate shapes |
| `src/safety/` | Force and torque margin filtering and monitoring |
| `src/kinematics/` | Heavy numerics: forward kinematics, centerline sampling, and shape solving (pybind11 extension `retarget._kernel`) |
| `src/simulation/` | Viewer/Gazebo joint control backend and wall contact plugin |
| `scripts/device/` | Joint panel, centerline display, dual-stick display and calibration |
| `scripts/teleop/` | DRAGON joint, position, and attitude control |
| `scripts/simulation/` | Haptics test window (`haptics.py`), ground demo trajectories, hula-hoop RViz display and contact logs |
| `scripts/retarget/` | Shared Python retargeting module (URDF parsing, configuration checks, joint mapping, contact inputs, rotations) |
| `srv/` | Shape feasibility and joystick calibration service definitions |
| `figures/scripts/` | Offline plots and the `launch/system.svg` generator. `panel_video.py` produces a four-panel video with centerlines (2 s per pose) and a shape error CSV. Use `--poses 234 648 400` for one-based rows from `static.npz` at the configured N with display-only transitions, or `--flight flight.csv` for simulated flight measurements. |
| `figures/scripts/replay_samples.py` | `--static 500` finds the minimum N using forward kinematics on 500 independent bimanual ROM poses per seed with calibrated directions. `--selection <output>/selection.csv --samples 20` generates flight inputs with trapezoidal weights at N=20, updating the target at 10 Hz without waiting for convergence. Omit `--samples` for the smallest accepted N. Use `--wait-for-settle` to reproduce the previous schedule. Keep `runs.csv` with the bag. `--hands 500` compares endpoint weights for single and dual arms on static poses, 30 s holds and continuous motion in `hands.csv`. These commands run without Gazebo. |
| `figures/scripts/hover_replay.py` | Replay bimanual commands in isolated Gazebo. Select the recorded N with `--samples` and the one-based motion index with `--run`. Replay stops on loss of HOVER or CoG height below 0.30 m. |
| `figures/scripts/hover_report.py` | The FullVectoring check fails on any HOVER PID error exceeding 0.10 m in XY, 0.10 m in altitude or 0.10 rad in yaw. A CoG height below 0.30 m counts separately as a fall. Control margins are shown when recorded. |
| `figures/scripts/hover_study.py` | `hover_study.py <output>` reads `runs.csv` and each `seed<number>/flight.bag` or extracted `telemetry.npz`. Exports the original flight verdict alongside offline checks of one-second gimbal span, joint angle and speed limits, CoG orientation and position vibration, and event postures. Use `-o <new directory>` to rescore archived NPZ data separately. |
| `figures/scripts/panel_video.py` | `panel_video.py <Phase 2 output> --study` shows five segments per run covering typical responses and error and tilt peaks. Each segment shows 1 s of input motion and 1 s of hold. Use `--study --realtime` for 1× playback including the complete holds. Both modes show original PID peaks and test limits. See `clips.csv` for the source timestamps. |
| `figures/yyyyMMdd_HHmmss_name_commitID/` | Saved figures, CSVs, summaries, and recordings |
| `rosbags/` | Local ROS bag recordings (not tracked by Git) |

### Launch diagram

![Launch diagram](launch/system.svg)

### Usage

```bash
catkin build spinal dracomancer
source devel/setup.bash
```

Simulation:

```bash
# RViz and joint sliders (backend:=gazebo to operate in Gazebo)
roslaunch dracomancer bringup.launch
# Standalone static haptics test (no bringup required)
roslaunch dracomancer haptics.launch simulation:=true
# Ground-based DRAGON shape demo
roslaunch dracomancer shape_demo.launch
# DRAGON teleoperation: DRAGON (choose the world with worldtype), Dracomancer (viewer), and the control set
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false
roslaunch dracomancer bringup.launch
roslaunch dracomancer teleop.launch simulation:=true enabled:=true
# Hula-hoop course with the RViz display
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=hula_hoop
rosrun dracomancer scenario.py hoops _world:=hula_hoop
# Third-person (TPS) view
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false tps_mode:=true
roslaunch dracomancer teleop.launch sim:=true tps_mode:=true enabled:=true
```

- Select each arm's input independently. In `Hand wrench`, enter the force and moment at the hand point (last point for that arm in `shape.yaml`) in world axes (+X right, +Y forward, +Z up). Joint angles (degrees) determine the torques via Jᵀw. In `Servo torque`, type individual torques or drag the bars.
- Each joint is clipped to `max_torque` in `joints.yaml` (default ±2 N·m). Red bars indicate clipping. `Zero all loads` clears both arms. Changes publish angles and bounded torques only on `/dracomancer/haptics/joint_states`. No commands are sent to hardware or Gazebo.

Hardware:

```bash
# Read-only preview (Khadas) and the Dracomancer and DRAGON display on the master PC
roslaunch dracomancer bringup.launch backend:=preview   # Khadas
roslaunch dracomancer view.launch                       # master PC
# Hardware control: the device side (Khadas) and the control set
roslaunch dracomancer bringup.launch backend:=hardware config:=<calibrated YAML>
roslaunch dracomancer teleop.launch enabled:=true enable_feasibility_gate:=true
# First-time left-stick calibration (with the bridge running)
rosrun dracomancer joystick --calibrate _js_raw_topic:=/dracomancer/joystick/raw/left _yaml_path:="$HOME/.ros/dracomancer-joystick-left.yaml"
```

- When DRAGON's `bringup.launch` sets `/dragon/is_simulation` to `true`, the room's XYZ limits are disabled even with a physical Dracomancer. Hardware and unknown targets retain the default limits. Dracomancer's own `sim` flag selects the input device mode.
- Gazebo shows a tracking view and front and side views of the nearest hoop by default for `worldtype:=hula_hoop`. Pass `multi_view:=false` to DRAGON for a single view. Keep `tps_mode:=false` for IMU yaw tracking.
- With the default `joystick_view:=false`, right stick translation follows the right gripper and is projected onto the world XY plane. The left stick controls roll and pitch in the left gripper frame. Anchor compensation for shape and attitude changes remains active.
- Outside TPS mode, hold right to ascend (+Z), left to descend (−Z), or both for zero vertical input. The default vertical speed limit is 0.2 m/s.
- Face forward when starting `pose.launch` or `teleop.launch`. The first valid orientation from each of the Spinal IMU (`/dracomancer/imu`, `spinal/Imu`) and DRAGON CoG odometry (`/dragon/uav/cog/odom`) sets its own launch reference. Pass `enable_imu_yaw:=false` to disable yaw tracking.
- With IMU yaw tracking enabled, the attitude node publishes the operator's relative rotation about world Z on `/dracomancer/imu/yaw` (`std_msgs/Float64`, −π to π rad, positive to the left). It reports the angle before rate limiting for each valid IMU sample, including before HOVER and at rest.
- After the HOVER delay (default 3 s), DRAGON tracks the reference heading plus the operator's relative turn (default limit 0.3 rad/s). Missing IMU data holds the yaw command. Reconnecting or re-enabling preserves the latest references.
- To turn farther in normal mode, press both sticks for at least 1 s. Once `/dracomancer/imu/yaw` reads zero, keep both pressed and turn your body back. The yaw command holds steady. Releasing either stick resumes tracking from that orientation. This requires enabled controls, IMU yaw tracking and fresh data from both sticks, the IMU and CoG odometry.
- Before flight, turn left and right on the ground and pause at each heading. Check that relative yaw from the Spinal orientation stays positive on the left, negative on the right and returns near zero when facing forward. Do not fly with this input if its sign reverses after you stop.
- With `tps_mode:=true` the camera sets the direction. The left stick orbits the view, pressing it resets the view, and pressing the right stick switches between position and attitude control (presses count only with the stick near the center).
- `teleop.launch` disables position, attitude and shape input by default. To use all three, launch with `enabled:=true`. You can then switch them together on `/dracomancer/enabled` (`std_msgs/Bool`).
- Run `rostopic pub -1 /dracomancer/enabled std_msgs/Bool 'data: true'` to enable the running controllers. Replace `true` with `false` to disable them.
- In `shape.launch` and `teleop.launch`, set `enable_feasibility_gate:=true` to check shape commands and monitor current force and torque margins together. Both are off by default.
- The monitor filters external `/dragon/debug/fc_f_min` and `/dragon/debug/fc_t_min` messages and publishes `/dracomancer/dragon_shape_safety_scale`. The shape controller does not use this scale to slow or stop motion.
- Check that both inputs are updating. By default, the scale also reads 1 before the first pair arrives and after both streams stop for over 0.5 s. If only one stream stops, its last value remains in use.
- In `dual_shape`, the operator's right, forward and up directions map to +X, +Y and +Z in DRAGON's body frame (`fc`). A horizontal ring maps to XY and an upright ring parallel to the chest maps to XZ.
- In `shape.yaml`, `shape.weights` assigns 3 to each endpoint and 1 to interior samples. The right and left hands map to the link4 tail and link1 origin respectively. In single-arm mode the first point is fixed and the last is the hand. Set both endpoints to 0.5 to restore trapezoidal weights.
- To drive the servos, set `calibrated: true` in the [hardware configuration](config/device/hardware.yaml) with the calibration and current and torque limits.
- The study treats signed device joint angles relative to URDF 0 rad as human joint angles and omits fitting error. In the [joint mapping](config/control/shape.yaml), negative URDF rotation corresponds to ulnar deviation for IDs 6 and 16 and palmar flexion for IDs 7 and 17. Using `joint` / `dual_joint` on hardware requires full calibration.
- Monitor and calibrate the servos with `Plugins → aerial robot → Servo Monitor` in rqt (`QT_QPA_PLATFORM=xcb rqt` on Wayland).
- Every bringup backend uses `/dracomancer`, so run only one bringup. Record with `rosbag record`.

#### Dual-stick display and calibration

- In `pose.launch` and `teleop.launch`, **`joystick_view:=true` opens the viewer and enables vertical motion from stick tilt**. TPS also defaults to horizontal translation only and keeps its buttons for camera reset and mode switching.
- With `enabled:=true` at launch, the position node monitors `/dracomancer/joystick/scaled/{right,left}` separately. It logs an `ERROR` with the side and topic after 3 s without an initial valid sample or a 1 s interruption. The node stays running and logs an `INFO` on recovery.

```bash
rosrun dracomancer joystick_view.py   # Live or during rosbag play
rosbag record -O sticks.bag /dracomancer/joystick/scaled/{left,right}
rosrun dracomancer joystick_view.py sticks.bag   # Play, pause, seek and adjust speed without a ROS master
```

- The viewer reads calibrated `sensor_msgs/Joy` messages. Append `--input-ns /other` to the viewer command for a different namespace.
- Right is +X and forward is +Y. Diagonals retain both axis values even outside the circle. A yellow ring and `PRESSED` indicate a held button.
- Each side shows `NO SIGNAL` after 0.5 s without input or `NOT RECORDED` if absent from the bag.

**Calibration** (PC and Khadas on the same ROS master)

1. Stop teleoperation and bag playback. Run `roslaunch dracomancer bringup.launch backend:=preview publish_measured:=false` on Khadas and `rosrun dracomancer joystick_view.py` on the PC. The GUI does not block control commands.
2. Release the stick, select `Calibrate left` or `Calibrate right`, and keep it still for 2 seconds. Move to all four stops and sweep the rim.
3. Select `Review` to preview the result, release the stick, then select `Save and apply…`. Confirm to write the decoder's configured YAML via `/dracomancer/joystick/raw/{left,right}/calibrate` and apply it immediately. Select `Cancel` to discard.

- Requires standard Joystick2 axes 0 and 1 without inversion. Calibration uses raw samples and aborts on a gap longer than 0.5 s. Direct bag playback is read-only.

#### Launch arguments

Configuration paths are relative to the package.

| Argument | Launch | Default | Use |
| --- | --- | --- | --- |
| `backend` | bringup | `viewer` | Device setup (`viewer` / `gazebo` / `hardware` / `preview`) |
| `simulation` | haptics | `true` | Open the haptics test window. `false` starts no nodes |
| `robot_ns` | bringup, shape, view | `dracomancer` | Dracomancer namespace |
| `device_ns` | pose | `dracomancer` | Dracomancer namespace |
| `target_ns` | shape | `dragon` | DRAGON namespace (`robot_ns` in pose) |
| `rviz` | bringup, shape_demo | bringup: `true` for `viewer` and `gazebo`; shape_demo: `true` | RViz display |
| `centerline` | bringup, view | bringup: same as `rviz`; view: `true` | Display of the arm centerlines used for mapping |
| `panel` | bringup | `true` | Joint slider and torque GUI (not started in `preview`) |
| `gui` | bringup, shape_demo | `true` | Gazebo window |
| `mount_height` | bringup | 1.0 for `gazebo`, otherwise 0.0 | Height of the back center [m] |
| `config` | bringup | `config/device/hardware.yaml` | Hardware configuration (servo IDs and calibration) |
| `spinal_ns` | bringup | `/dracomancer` | Namespace of the Spinal topics |
| `connect_fc` | bringup | `true` | Start the Spinal bridge, servo monitor, and joystick decoders for `hardware` and `preview` |
| `fc_serial_port` | bringup | `/dev/ttyUSB0` | Spinal serial port |
| `bridge_config` | bringup | `config/device/bridge.yaml` | Baud and joystick calibration YAML paths |
| `both_arm` | bringup | `true` | Read both arms in `preview` (`false`: right arm only) |
| `publish_measured` | bringup | `true` | Publish the `preview` measurements on `measured_joint_states` (`false`: display only) |
| `simulation`, `sim` | shape, teleop | `false` | Set to `true` for Dracomancer input from `viewer` or `gazebo`. Explicit `simulation` takes precedence over `sim` |
| `mapping_mode` | shape, teleop, shape_demo | `dual_shape` | Arm-to-DRAGON mapping (`shape` / `joint` / `dual_shape` / `dual_joint`) |
| `shape_config` | shape, pose, teleop, shape_demo | `config/control/shape.yaml` | Mapping and teleoperation settings |
| `enabled` | shape | `false` | Enable shape tracking at startup |
| `enable_feasibility_gate` | shape, teleop | `false` | Monitor force and torque margins and hold the last command if the candidate shape or rate-limited command fails the margin checks |
| `only_hovering` | shape, teleop | `true` | Send joint commands only in HOVER. Position and attitude conditions stay unchanged |
| `anchor_mode` | pose | `mid` | Point of DRAGON kept in place while its shape changes (`mid` / `tail` / `none`) |
| `input_ns` | pose | `/dracomancer` | Joystick and IMU namespace |
| `calibrate_joysticks` | pose | `false` | Publish calibrated input from a raw source without the bridge |
| `joystick_view` | pose, teleop | `false` | `false` limits stick translation to world XY. `true` shows both sticks and allows tilt to command Z |
| `enabled` | pose | `true` | Enable position and attitude input. Setting this to `false` preserves the selected anchor compensation |
| `enabled` | teleop | `false` | Enable position, attitude and shape input together at startup. Dual-arm modes retain anchor compensation when `false` |
| `enable_imu_yaw` | pose, teleop | `true` | Track operator yaw with the IMU in normal mode. Disabled in TPS mode |
| `tps_mode` | pose, teleop | `false` | Third-person view (camera-relative sticks and the third-person camera); combine with `tps_mode` of DRAGON's bringup |
| `linear_speed`, `angular_speed` | pose | Empty (configured speeds) | Translation including vertical motion [m/s] and rotation including yaw [rad/s] limits |
| `motion` | shape_demo | `false` | Demo trajectory (`false` manual, `true` or `sine` sine wave, `natural` seeded) |
| `geometry_only` | shape_demo | `false` | Check the geometric mapping with feasibility checks and margin monitoring disabled |
