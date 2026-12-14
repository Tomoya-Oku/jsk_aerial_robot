# Dracomancer

## 日本語

### 概要

- 多リンク飛行ロボット DRAGON を遠隔操作するための両腕型操作インタフェース。
- 各腕は XM430-W350-R サーボ 7 軸。1 つの Spinal の 2 つの UART（RS485）で両腕の関節角の計測とトルク出力を行う。
- 操作者の腕形状を DRAGON の形状へ写像し、可行性判定による形状ゲートと力覚フィードバックを備える。左右のスティックで DRAGON の位置・姿勢を操作する。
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
| `launch/` | 起動ファイル（機器側の `bringup`、操作一式の `teleop`、形状写像の `shape`、スティック操作の `pose`、力覚の `haptics`、地上デモの `shape_demo`、別 PC 表示の `view`）と起動構成図 `system.svg` |
| `src/device/` | Spinal 直結制御、計測プレビュー、サーボ監視、ジョイスティック入力・校正の C++ ノード |
| `src/control/` | 出力排他と角速度制限の C++ 基礎機能 |
| `src/feasibility/` | 候補形状の可行性を評価する ROS サービス |
| `src/safety/` | 力・トルク余裕のフィルタと監視 |
| `src/kinematics/` | 形状写像の求解・写像ヤコビアン・接触ヤコビアンなど計算負荷の大きい処理（pybind11 拡張 `retarget._kernel`） |
| `src/simulation/` | viewer／Gazebo の関節制御と壁接触プラグイン |
| `scripts/device/` | 関節操作 GUI、中心線と左右スティック入力の表示 |
| `scripts/teleop/` | DRAGON の関節角・位置・姿勢の操作 |
| `scripts/haptics/` | 力覚フィードバック |
| `scripts/simulation/` | 地上デモの軌道、フラフープの RViz 表示と接触ログ |
| `scripts/retarget/` | 写像の共通 Python モジュール（URDF 読み込み・設定検証・関節写像・接触入力・出力排他・回転変換） |
| `srv/` | 形状可行性サービスの定義 |
| `figures/scripts/` | オフラインの作図と `launch/system.svg` の生成。`panel_video.py` は中心線付き4画面動画（1姿勢2秒）と形状誤差 CSV を生成。`--poses 234 648 400` で `static.npz` の指定行（1始まり）を設定中の N で描画し、姿勢間は表示用に補間。`--flight flight.csv` で飛行中の計測値を使用 |
| `figures/scripts/replay_samples.py` | `--static 500` で両腕の校正済み ROM から各シード500姿勢を独立に生成し、順運動学による形状比較で最小 N を選定。`--selection <結果ディレクトリ>/selection.csv --samples 20` で N=20 の飛行用指令列を生成（省略時は合格した最小 N）。収束を待たず10 Hzで最新入力に切り替え、`--wait-for-settle` で従来の収束待ちを再現。`runs.csv` を指令bagと一緒に保存する。Gazebo は起動しない |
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
# DRAGON の地上形状操作デモ
roslaunch dracomancer shape_demo.launch
# DRAGON の遠隔操作：DRAGON（ワールドは worldtype で選ぶ）、Dracomancer（viewer）、操作一式
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false
roslaunch dracomancer bringup.launch
roslaunch dracomancer teleop.launch hardware:=false
# 接触壁と力覚フィードバック
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=contact_wall
roslaunch dracomancer teleop.launch hardware:=false enable_haptics:=true
# フラフープのコースと RViz 表示
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=hula_hoop
rosrun dracomancer scenario.py hoops _world:=hula_hoop
# 三人称（TPS）視点
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false tps_mode:=true
roslaunch dracomancer teleop.launch hardware:=false tps_mode:=true
```

実機:

```bash
# 読み取り専用プレビュー（Khadas）と、マスタ PC での Dracomancer・DRAGON の表示
roslaunch dracomancer bringup.launch backend:=preview   # Khadas
roslaunch dracomancer view.launch                       # マスタ PC
# 実機制御：機器側（Khadas）と操作一式
roslaunch dracomancer bringup.launch backend:=hardware config:=<校正済みYAML>
roslaunch dracomancer teleop.launch                     # 力覚も使う場合は enable_haptics:=true
# 左スティックの初回校正（ブリッジ起動中）
rosrun dracomancer joystick --calibrate _js_raw_topic:=/dracomancer/joystick/raw/left _yaml_path:="$HOME/.ros/dracomancer-joystick-left.yaml"
```

- 右スティックで位置、左スティックで姿勢（roll・pitch）を操作する。既定ではグリッパの向きが基準で、押している間は yaw（右：時計回り、左：反時計回り）。
- `tps_mode:=true` ではカメラが基準。左スティックで視点を回し、左押下で視点リセット、右押下で位置／姿勢操作を切り替える（押下はスティックを中央付近に戻したときだけ有効）。
- DRAGON への形状指令は `/dracomancer/enabled`（`std_msgs/Bool`）で有効化する。
- `dual_shape` では操作者の右・前・上を DRAGON の機体座標系（`fc`）の +X・+Y・+Z に対応させる。床と平行な形状は XY 平面、胸の前に立てた輪は XZ 平面に対応する。
- 力覚は、実機ではパネルの HOLD を押している間だけ出力する。モードは `/dracomancer/haptic_feedback` に従い、`haptics.launch` 終了後も残るので、手動トルクに戻すには `teleop.launch` を起動するか `rosparam set /dracomancer/haptic_feedback false` を実行する。
- 実機駆動には、[実機設定](config/device/hardware.yaml)を `calibrated: true` にして校正値と電流・トルク上限を設定する。
- 本研究では、URDF の 0 rad を基準に符号をそろえたデバイス関節角を人体の関節角とみなし、装着誤差はモデル化しない。[関節対応](config/control/shape.yaml)では、ID 6・16 の負回転を尺屈、ID 7・17 の負回転を掌屈とする。実機の `joint` / `dual_joint` を有効にするには全体の校正が必要。
- サーボの監視と校正は rqt の `Plugins → aerial robot → Servo Monitor` で行う（Wayland では `QT_QPA_PLATFORM=xcb rqt`）。
- bringup はどの backend でも `/dracomancer` を使うため、1 つだけ起動する。記録は `rosbag record` で行う。

#### 左右スティックの表示

- `pose.launch` と `teleop.launch` では自動起動する。画面のない環境では `joystick_view:=false` を指定する。

```bash
rosrun dracomancer joystick_view.py   # リアルタイム（rosbag play でも可）
rosbag record -O sticks.bag /dracomancer/joystick/scaled/{left,right}
rosrun dracomancer joystick_view.py sticks.bag   # ROS マスタ不要。再生・一時停止、シーク、速度変更
```

- 校正済みの `sensor_msgs/Joy` を使用。名前空間を変える場合は表示コマンドに `--input-ns /別名` を追加する。
- 右が +X、前が +Y。斜め入力は円の外まで各軸の値を保つ。押し込み中は黄色の二重丸と `PRESSED` を表示する。
- 0.5 秒以上入力が途切れると `NO SIGNAL`、bag に記録のない側は `NOT RECORDED` と表示する。

#### Launch 引数

設定ファイルのパスはパッケージからの相対表記。

| 引数 | Launch | 既定値 | 用途 |
| --- | --- | --- | --- |
| `backend` | bringup | `viewer` | 機器側の構成（`viewer` / `gazebo` / `hardware` / `preview`） |
| `robot_ns` | bringup・shape・haptics・view | `dracomancer` | Dracomancer の名前空間 |
| `device_ns` | pose | `dracomancer` | Dracomancer の名前空間 |
| `target_ns` | shape・haptics | `dragon` | DRAGON の名前空間（pose では `robot_ns`） |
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
| `hardware` | shape・haptics・teleop | `true` | 実機 Dracomancer の入力（`viewer`・`gazebo` では `false`） |
| `mapping_mode` | shape・haptics・teleop・shape_demo | `dual_shape` | 腕から DRAGON への写像（`shape` / `joint` / `dual_shape` / `dual_joint`） |
| `shape_config` | shape・pose・haptics・teleop・shape_demo | `config/control/shape.yaml` | 写像と操作の設定 |
| `enabled` | shape・teleop | `false` | 起動直後から DRAGON に形状指令を出す |
| `enable_feasibility_gate` | shape | `true` | 候補姿勢と速度制限後の指令について、力とトルクの余裕を個別に閾値と比較する |
| `enable_volume_radius_monitor` | shape | `false` | 外部から `debug/fc_f_min` と `debug/fc_t_min` を配信する場合にフィルタと監視を起動する |
| `publish_joints_only_when_hovering` | shape | `true` | ホバリング中だけ関節指令を出す |
| `anchor_mode` | pose・haptics | pose は `mid`、haptics は両腕写像で `mid`・ほかは `none` | 形状変化時に位置を保つ DRAGON の点（`mid` / `tail` / `none`） |
| `input_ns` | pose | `/dracomancer` | ジョイスティックの名前空間 |
| `calibrate_joysticks` | pose | `false` | ブリッジを使わない生入力から校正済み入力を配信 |
| `joystick_view` | pose・teleop | `true` | 左右のスティック入力を別ウィンドウに表示する |
| `enable_position_control` | pose・teleop | `true` | スティックで位置・姿勢を操作する |
| `tps_mode` | pose・teleop | `false` | 三人称視点（カメラ基準のスティックと三人称カメラ）。DRAGON の bringup の `tps_mode` と組み合わせる |
| `linear_speed`・`angular_speed` | pose | 空（設定値を使用） | スティック指令の並進 [m/s]・回転 [rad/s] の上限 |
| `enable_haptics` | haptics・teleop | haptics は `true`、teleop は `false` | 力覚を起動し、実機ドライバを力覚出力に切り替える |
| `motion` | shape_demo | `false` | デモの軌道（`false` 手動、`true`・`sine` 正弦波、`natural` 固定シード） |
| `geometry_only` | shape_demo | `false` | 可行性判定なしで幾何写像だけを確認する |

## English

### Overview

- A dual-arm operator interface for teleoperating DRAGON, a multilinked aerial robot.
- Each arm has seven XM430-W350-R servos. One Spinal measures joint angles and outputs torque for both arms through two UARTs (RS485).
- It maps the operator's arm shape to DRAGON's shape, with a feasibility-based shape gate and force feedback. The two sticks control DRAGON's position and attitude.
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
| `launch/` | Launch files (`bringup` for the device, `teleop` for the control set, `shape` for shape mapping, `pose` for stick control, `haptics` for force feedback, `shape_demo` for the ground demo, `view` for a remote display) and the launch diagram `system.svg` |
| `src/device/` | C++ nodes for direct Spinal control, measurement preview, servo monitoring, and joystick input and calibration |
| `src/control/` | C++ core: output ownership and joint rate limits |
| `src/feasibility/` | ROS service that evaluates the feasibility of candidate shapes |
| `src/safety/` | Force and torque margin filtering and monitoring |
| `src/kinematics/` | Heavy numerics: shape solve, mapping Jacobian, and contact Jacobian (pybind11 extension `retarget._kernel`) |
| `src/simulation/` | Viewer/Gazebo joint control backend and wall contact plugin |
| `scripts/device/` | Joint panel GUI, centerline and dual-stick displays |
| `scripts/teleop/` | DRAGON joint, position, and attitude control |
| `scripts/haptics/` | Force feedback |
| `scripts/simulation/` | Ground demo trajectories, and hula-hoop RViz display and contact logs |
| `scripts/retarget/` | Shared Python retargeting module (URDF parsing, configuration checks, joint mapping, contact inputs, output ownership, rotations) |
| `srv/` | Shape feasibility service definition |
| `figures/scripts/` | Offline plots and the `launch/system.svg` generator. `panel_video.py` produces a four-panel video with centerlines (2 s per pose) and a shape error CSV. Use `--poses 234 648 400` for one-based rows from `static.npz` at the configured N with display-only transitions, or `--flight flight.csv` for simulated flight measurements. |
| `figures/scripts/replay_samples.py` | `--static 500` finds the minimum N using forward kinematics on 500 independent bimanual ROM poses per seed with calibrated directions. `--selection <output>/selection.csv --samples 20` generates flight inputs at N=20, updating the target at 10 Hz without waiting for convergence. Omit `--samples` for the smallest accepted N. Use `--wait-for-settle` to reproduce the previous schedule. Keep `runs.csv` with the bag. Neither command launches Gazebo. |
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
# Ground-based DRAGON shape demo
roslaunch dracomancer shape_demo.launch
# DRAGON teleoperation: DRAGON (choose the world with worldtype), Dracomancer (viewer), and the control set
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false
roslaunch dracomancer bringup.launch
roslaunch dracomancer teleop.launch hardware:=false
# Contact wall with force feedback
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=contact_wall
roslaunch dracomancer teleop.launch hardware:=false enable_haptics:=true
# Hula-hoop course with the RViz display
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=hula_hoop
rosrun dracomancer scenario.py hoops _world:=hula_hoop
# Third-person (TPS) view
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false tps_mode:=true
roslaunch dracomancer teleop.launch hardware:=false tps_mode:=true
```

Hardware:

```bash
# Read-only preview (Khadas) and the Dracomancer and DRAGON display on the master PC
roslaunch dracomancer bringup.launch backend:=preview   # Khadas
roslaunch dracomancer view.launch                       # master PC
# Hardware control: the device side (Khadas) and the control set
roslaunch dracomancer bringup.launch backend:=hardware config:=<calibrated YAML>
roslaunch dracomancer teleop.launch                     # add enable_haptics:=true for force feedback
# First-time left-stick calibration (with the bridge running)
rosrun dracomancer joystick --calibrate _js_raw_topic:=/dracomancer/joystick/raw/left _yaml_path:="$HOME/.ros/dracomancer-joystick-left.yaml"
```

- The right stick controls position and the left stick attitude (roll and pitch). By default the grippers set the direction, and holding a stick button yaws (right: clockwise, left: counterclockwise).
- With `tps_mode:=true` the camera sets the direction. The left stick orbits the view, pressing it resets the view, and pressing the right stick switches between position and attitude control (presses count only with the stick near the center).
- Enable DRAGON shape commands with `/dracomancer/enabled` (`std_msgs/Bool`).
- In `dual_shape`, the operator's right, forward and up directions map to +X, +Y and +Z in DRAGON's body frame (`fc`). A horizontal ring maps to XY and an upright ring parallel to the chest maps to XZ.
- On hardware, force feedback is output only while the panel HOLD is pressed. The mode follows `/dracomancer/haptic_feedback`, which remains after `haptics.launch` exits; to return to manual torque, start `teleop.launch` or run `rosparam set /dracomancer/haptic_feedback false`.
- To drive the servos, set `calibrated: true` in the [hardware configuration](config/device/hardware.yaml) with the calibration and current and torque limits.
- The study treats signed device joint angles relative to URDF 0 rad as human joint angles and omits fitting error. In the [joint mapping](config/control/shape.yaml), negative URDF rotation corresponds to ulnar deviation for IDs 6 and 16 and palmar flexion for IDs 7 and 17. Using `joint` / `dual_joint` on hardware requires full calibration.
- Monitor and calibrate the servos with `Plugins → aerial robot → Servo Monitor` in rqt (`QT_QPA_PLATFORM=xcb rqt` on Wayland).
- Every bringup backend uses `/dracomancer`, so run only one bringup. Record with `rosbag record`.

#### Dual-stick display

- Both `pose.launch` and `teleop.launch` open the viewer by default. Use `joystick_view:=false` for headless operation.

```bash
rosrun dracomancer joystick_view.py   # Live or during rosbag play
rosbag record -O sticks.bag /dracomancer/joystick/scaled/{left,right}
rosrun dracomancer joystick_view.py sticks.bag   # Play, pause, seek and adjust speed without a ROS master
```

- The viewer reads calibrated `sensor_msgs/Joy` messages. Append `--input-ns /other` to the viewer command for a different namespace.
- Right is +X and forward is +Y. Diagonals retain both axis values even outside the circle. A yellow ring and `PRESSED` indicate a held button.
- Each side shows `NO SIGNAL` after 0.5 s without input or `NOT RECORDED` if absent from the bag.

#### Launch arguments

Configuration paths are relative to the package.

| Argument | Launch | Default | Use |
| --- | --- | --- | --- |
| `backend` | bringup | `viewer` | Device setup (`viewer` / `gazebo` / `hardware` / `preview`) |
| `robot_ns` | bringup, shape, haptics, view | `dracomancer` | Dracomancer namespace |
| `device_ns` | pose | `dracomancer` | Dracomancer namespace |
| `target_ns` | shape, haptics | `dragon` | DRAGON namespace (`robot_ns` in pose) |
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
| `hardware` | shape, haptics, teleop | `true` | Real Dracomancer input (`false` for `viewer` and `gazebo`) |
| `mapping_mode` | shape, haptics, teleop, shape_demo | `dual_shape` | Arm-to-DRAGON mapping (`shape` / `joint` / `dual_shape` / `dual_joint`) |
| `shape_config` | shape, pose, haptics, teleop, shape_demo | `config/control/shape.yaml` | Mapping and teleoperation settings |
| `enabled` | shape, teleop | `false` | Send shape commands to DRAGON from startup |
| `enable_feasibility_gate` | shape | `true` | Check separate force and torque margins for the candidate and the rate-limited command |
| `enable_volume_radius_monitor` | shape | `false` | Filter and monitor externally supplied `debug/fc_f_min` and `debug/fc_t_min` |
| `publish_joints_only_when_hovering` | shape | `true` | Send joint commands only while hovering |
| `anchor_mode` | pose, haptics | pose: `mid`; haptics: `mid` for dual mapping, otherwise `none` | Point of DRAGON kept in place while its shape changes (`mid` / `tail` / `none`) |
| `input_ns` | pose | `/dracomancer` | Joystick namespace |
| `calibrate_joysticks` | pose | `false` | Publish calibrated input from a raw source without the bridge |
| `joystick_view` | pose, teleop | `true` | Show both sticks in a separate window |
| `enable_position_control` | pose, teleop | `true` | Control position and attitude with the sticks |
| `tps_mode` | pose, teleop | `false` | Third-person view (camera-relative sticks and the third-person camera); combine with `tps_mode` of DRAGON's bringup |
| `linear_speed`, `angular_speed` | pose | Empty (configured speeds) | Translation [m/s] and rotation [rad/s] limits of stick commands |
| `enable_haptics` | haptics, teleop | haptics: `true`; teleop: `false` | Start force feedback and switch the hardware driver to haptic output |
| `motion` | shape_demo | `false` | Demo trajectory (`false` manual, `true` or `sine` sine wave, `natural` seeded) |
| `geometry_only` | shape_demo | `false` | Check the geometric mapping without feasibility gating |
