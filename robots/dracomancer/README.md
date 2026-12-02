# Dracomancer

## 日本語

### 概要

Dracomancerは、多リンク飛行ロボットDRAGONを遠隔操作するための両腕型操作インタフェースである。
各腕はXM430-W350-Rサーボ7軸で構成し、Spinal（RS485直結）経由で関節角の計測とトルク出力を行う。
操作者の腕形状をDRAGONの形状へ写像し、可行性判定による形状ゲートと力覚フィードバックを備える。
RVizプレビューとGazeboシミュレーションに対応し、標準名前空間は`/dracomancer`。制御理論は修士論文を正本とする。

### ディレクトリ構成

| 場所 | 内容 |
| --- | --- |
| `urdf/` | CAD由来のURDFと標準・アセンブリ共通のXacro。全関節角ゼロで両腕を伸ばして真下に下ろし、手首（ID 6・16）は90°曲げて水平にし、手先（ID 7・17）を地面と平行にする |
| `meshes/` | CAD基部・左右共用の腕部品・左右別の手首部品のSTL |
| `config/model/` | 関節定義、CAD情報、関節対応表 |
| `config/device/` | 実機設定（`hardware.yaml`、サーボIDを含む）とジョイスティック校正値 |
| `config/control/` | 形状写像・操作の設定（`shape.yaml`）、DRAGON依存の可行性・安全閾値（`safety.yaml`） |
| `config/simulation/` | Gazeboのコントローラと接触壁の設定 |
| `config/visualization/` | RViz・PlotJugglerの表示設定 |
| `launch/` | 起動ファイル（`bringup`、`shape_demo`、`haptics`、別PC表示用の`view`ほか）と起動構成図`system.svg` |
| `src/device/` | Spinal直結制御、計測プレビュー、両腕のサーボ監視、ジョイスティック入力・校正のC++ノード |
| `src/control/` | 出力排他と角速度制限のC++基礎機能 |
| `src/feasibility/` | 候補形状の可行性を評価するROSサービス |
| `src/safety/` | 力・トルク余裕のフィルタと監視 |
| `src/kinematics/` | 形状写像の求解・写像ヤコビアン・接触ヤコビアンなど計算負荷の大きい処理（pybind11拡張`retarget._kernel`） |
| `src/simulation/` | viewer／Gazeboの関節制御と壁接触プラグイン |
| `scripts/device/` | 関節操作GUIと中心線の表示 |
| `scripts/teleop/` | DRAGONの関節角・位置・姿勢の操作 |
| `scripts/haptics/` | 力覚フィードバック |
| `scripts/simulation/` | 地上デモの軌道と接触壁の設置 |
| `scripts/retarget/` | 写像の共通Pythonモジュール（URDF読み込み・設定検証・関節写像・接触入力・出力排他・回転変換） |
| `scripts/record.sh` | bringup起動中のROS bag記録 |
| `srv/` | 形状可行性サービスの定義 |
| `figures/scripts/` | オフラインの作図スクリプト（`launch/system.svg`の生成を含む） |
| `figures/yyyyMMdd_HHmmss_名前_commitID/` | 保存対象の図・CSV・集計・録画 |
| `rosbags/` | ローカルのROS bag記録（Git管理外） |

### 起動構成図

![起動構成図](launch/system.svg)

### 使い方

```bash
catkin build spinal dracomancer
source devel/setup.bash
```

シミュレーション:

```bash
# RVizと角度スライダ
roslaunch dracomancer bringup.launch
# Gazebo上でのDracomancerの角度・トルク操作
roslaunch dracomancer bringup.launch backend:=gazebo
# DRAGONの地上形状操作デモ（CAD外観は assembly:=true）
roslaunch dracomancer shape_demo.launch
# DRAGONシミュレーションと接触壁を用いた力覚フィードバック
roslaunch dracomancer haptics.launch simulation:=true
```

実機:

```bash
# 両腕の読み取り専用プレビュー（Khadas）と、マスタPCでのRViz表示（同じROSマスタに接続）
roslaunch dracomancer bringup.launch backend:=preview   # Khadas
roslaunch dracomancer view.launch                       # マスタPC
# 実機制御（校正済みの実機設定YAMLが必要）
roslaunch dracomancer bringup.launch backend:=hardware config:=<校正済みYAML>
# 実機の力覚フィードバック
roslaunch dracomancer haptics.launch config:=<校正済みYAML>
```

- 実機サーボの角度は、プレビュー（`backend:=preview`）・実機ドライバ（`backend:=hardware`）とも、サーボの計測値から各軸のゼロ点を引き、関節の回転方向と `2π/4096 rad/tick` を掛けて求める。ゼロ点は実機設定の `actuators/<関節名>/zero_tick`、未指定の軸は `2047 tick`。換算時の符号は右腕が ID 5 のみ負、左腕が ID 15 のみ正。
- `backend:=preview` では既定（`publish_measured:=true`）で、選択した腕の新鮮な実測角を `/dracomancer/measured_joint_states` に配信する。表示のみの場合は `publish_measured:=false` を指定する。両腕選択時は右腕・左腕の順に14軸をまとめる。配信元は実機ドライバとプレビューのどちらか一方にする。
- プレビューの起動時にSpinalの `get_board_info` が未登録または応答しない場合、ノードは応答を待って再試行する。選択した全ての腕のサーボ情報と最初の計測値が揃うと表示を開始する。
- `bridge.launch` は左右のSpinal生入力を `/dracomancer/joystick/raw/{right,left}` に配信する。校正YAMLが揃った側から、校正済み軸値とボタン状態を `/dracomancer/joystick/scaled/{right,left}` (`sensor_msgs/Joy`) に配信する。`pose.launch` は右を位置、左を姿勢の操作に使う。ブリッジ以外の生入力を使う場合は `pose.launch calibrate_joysticks:=true` を指定する。
- 左の初回校正はブリッジ起動中に `rosrun dracomancer joystick --calibrate _js_raw_topic:=/dracomancer/joystick/raw/left _yaml_path:="$HOME/.ros/dracomancer-joystick-left.yaml"` を実行する。画面の指示に従い、中央位置と可動範囲を計測すると保存して終了する。
- 両腕のブリッジ起動中は、rqt の `Plugins → aerial robot → Servo Monitor` で右腕・左腕の順にサーボを表示できる。読み取り専用の統合先は `/dracomancer/get_board_info` サービスと `/dracomancer/servo/states`、`/dracomancer/servo/torque_states` トピック。Wayland のプラグインがない環境では `QT_QPA_PLATFORM=xcb rqt` で起動する。
- サーボ本体を校正するときは、電流制御を停止して対象の関節を基準姿勢に置く。Servo Monitor で `Reference position (ticks)` を入力し、`arm` と `id` を確認して対象行の右クリックメニューから `joint calib` を選ぶ。Spinal は対象軸のトルク OFF を確認して書き込み、結果の角度と Homing Offset を返す。Position Control Mode では Homing Offset が ±1024 tick に制限されるため、範囲外の軸はホーンを回さずに、全関節0radの姿勢で Servo Monitor に表示される tick を `zero_tick` として実機設定に書けばよい（起動時に1回転以内の差は自動で補正）。
- `bringup.launch`の`backend:=preview`・`hardware`は既定でRVizと中心線を起動しない（同じPCで表示する場合は`rviz:=true`）。`view.launch`は別PCで起動中のbringupをRVizと中心線だけで表示する。bringupはどのbackendでも名前空間`/dracomancer`を使うため、bringupは1つだけ起動する。
- 形状写像（`mapping_mode`）の既定は両腕の形状ベース`dual_shape`（右腕のみは`shape`、関節対応は`joint`・`dual_joint`）。DRAGONへの指令は`/dracomancer/enabled`（`std_msgs/Bool`、起動時の既定は`enabled:=false`）で有効化し、`/dracomancer/shape/diagnostics`の`enabled`で状態を確認する。
- 実機 Dracomancer と Gazebo の DRAGON を併用する場合、Dracomancer の起動が先でも形状制御に実測角を渡せる。`/dracomancer/shape/diagnostics` の `input_clock` は実測のタイムスタンプを `ros`（制御と同じ時計）または `wall`（実時刻）で確認したことを示す。
- モデルの起動待ちは `/dracomancer/shape/diagnostics` の `status` に表示される。力・トルク余裕の監視は、受信できていた余裕値が途絶えたときに一度 `missing_inradius` を警告する。
- `haptics.launch`はSpinalブリッジを起動しない。同時に起動する場合は`connect_fc:=true`を付ける。
- 既定の[実機設定](config/device/hardware.yaml)は `calibrated: false` で、サーボ駆動を無効にしている。`zero_tick` だけを書いた軸は駆動せず、計測角を `joint_states`・`measured_joint_states` に配信する（`calibrated` の値によらない）。実機駆動には、`calibrated: true` にして使用する軸の校正値と電流・トルク上限を一式設定する。
- `bringup.launch`は既定で全トピックを`rosbags/`へ記録する（`record_bag:=false`で無効）。
- 作図スクリプトの既定出力先は`figures/yyyyMMdd_HHmmss_名前_commitID/`。保存する成果物はフォルダごとに`.gitignore`の除外対象から外す。

## English

### Overview

Dracomancer is a dual-arm operator interface for teleoperating DRAGON, a multilinked aerial robot.
Each arm has seven XM430-W350-R servos; joint angles are measured and torques are output through Spinal (direct RS485).
The operator's arm shape is mapped to DRAGON's shape, with a feasibility-based shape gate and haptic feedback.
It supports an RViz preview and Gazebo simulation. The default namespace is `/dracomancer`. The master's thesis is the reference for the control theory.

### Directory structure

| Path | Contents |
| --- | --- |
| `urdf/` | CAD-based URDF and shared Xacro. At zero joint angles, both arms extend straight down in the upright mount, with the wrists (IDs 6 and 16) bent 90 degrees to horizontal and the hands (IDs 7 and 17) parallel to the ground |
| `meshes/` | STL meshes: CAD base, arm parts shared by both sides, and side-specific wrist parts |
| `config/model/` | Joint definitions, CAD data, and joint mapping table |
| `config/device/` | Hardware configuration (`hardware.yaml`, including servo IDs) and joystick calibration |
| `config/control/` | Shape mapping and teleoperation settings (`shape.yaml`), DRAGON-dependent feasibility and safety thresholds (`safety.yaml`) |
| `config/simulation/` | Gazebo controllers and contact wall settings |
| `config/visualization/` | RViz and PlotJuggler layouts |
| `launch/` | Launch files (`bringup`, `shape_demo`, `haptics`, `view` for a remote display, and others) and the launch diagram `system.svg` |
| `src/device/` | C++ nodes for direct Spinal control, measurement preview, dual-arm servo monitoring, and joystick input and calibration |
| `src/control/` | C++ core: output ownership and joint rate limits |
| `src/feasibility/` | ROS service that evaluates the feasibility of candidate shapes |
| `src/safety/` | Force and torque margin filtering and monitoring |
| `src/kinematics/` | Heavy numerics: shape solve, mapping Jacobian, and contact Jacobian (pybind11 extension `retarget._kernel`) |
| `src/simulation/` | Viewer/Gazebo joint control backend and wall contact plugin |
| `scripts/device/` | Joint panel GUI and centerline visualization |
| `scripts/teleop/` | DRAGON joint, position, and attitude control |
| `scripts/haptics/` | Haptic feedback |
| `scripts/simulation/` | Ground demo trajectories and contact wall setup |
| `scripts/retarget/` | Shared Python retargeting module (URDF parsing, configuration checks, joint mapping, contact inputs, output ownership, rotations) |
| `scripts/record.sh` | ROS bag recording while bringup is running |
| `srv/` | Shape feasibility service definition |
| `figures/scripts/` | Offline plotting scripts (including the `launch/system.svg` generator) |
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
# RViz and joint sliders
roslaunch dracomancer bringup.launch
# Dracomancer position and torque control in Gazebo
roslaunch dracomancer bringup.launch backend:=gazebo
# Ground-based DRAGON shape demo (CAD appearance: assembly:=true)
roslaunch dracomancer shape_demo.launch
# Haptic feedback with the DRAGON simulation and a contact wall
roslaunch dracomancer haptics.launch simulation:=true
```

Hardware:

```bash
# Read-only preview of both arms (Khadas) and the RViz display on the master PC (same ROS master)
roslaunch dracomancer bringup.launch backend:=preview   # Khadas
roslaunch dracomancer view.launch                       # master PC
# Hardware control (requires a calibrated hardware YAML)
roslaunch dracomancer bringup.launch backend:=hardware config:=<calibrated YAML>
# Hardware haptic feedback
roslaunch dracomancer haptics.launch config:=<calibrated YAML>
```

- Both the preview (`backend:=preview`) and the hardware driver (`backend:=hardware`) compute real servo angles by subtracting each joint's zero from the servo reading and applying the joint direction and `2π/4096 rad/tick`. The zero is `actuators/<joint>/zero_tick` in the hardware configuration, or `2047 ticks` if unset. The right-arm sign is negative only for ID 5. The left-arm sign is positive only for ID 15.
- With `backend:=preview`, the preview publishes fresh measured angles for the selected arms on `/dracomancer/measured_joint_states` by default (`publish_measured:=true`). Set `publish_measured:=false` to view only. When both arms are selected, one message contains all 14 joints, right arm first. Run either the hardware driver or the preview as the sole publisher on this topic.
- If Spinal's `get_board_info` service is unavailable or fails to respond at startup, the preview waits and retries. The display starts once it has servo information and the first measurements for every selected arm.
- `bridge.launch` publishes the raw Spinal inputs to `/dracomancer/joystick/raw/{right,left}`. When each side's calibration YAML is available, it publishes calibrated axes and button state to `/dracomancer/joystick/scaled/{right,left}` (`sensor_msgs/Joy`). `pose.launch` uses the right stick for position and the left stick for attitude. For a raw source outside the bridge, use `pose.launch calibrate_joysticks:=true`.
- For first-time left-stick calibration, run `rosrun dracomancer joystick --calibrate _js_raw_topic:=/dracomancer/joystick/raw/left _yaml_path:="$HOME/.ros/dracomancer-joystick-left.yaml"` with the bridge running. Follow the prompts to measure the center and full travel. The command saves the calibration and exits.
- With the dual-arm bridge running, open `Plugins → aerial robot → Servo Monitor` in rqt to display the right arm followed by the left. The read-only aggregate interface provides the `/dracomancer/get_board_info` service and the `/dracomancer/servo/states` and `/dracomancer/servo/torque_states` topics. Use `QT_QPA_PLATFORM=xcb rqt` if the Wayland plugin is unavailable.
- To calibrate a servo, stop current control and place the joint at its reference pose. Enter `Reference position (ticks)`, check the `arm` and `id`, and choose `joint calib` from the row's context menu. Spinal verifies torque is off on that servo, writes the calibration, and returns the resulting position and Homing Offset. In Position Control Mode the Homing Offset is limited to ±1024 ticks. For a joint outside that range, you do not need to turn the servo horn: put all joints at 0 rad and write the tick shown in the Servo Monitor to the hardware configuration as `zero_tick`. Whole-turn differences are resolved at startup.
- With `backend:=preview` or `hardware`, `bringup.launch` does not start RViz or the centerline by default (add `rviz:=true` to show them on the same PC). `view.launch` shows a bringup running on another machine with only RViz and the centerline. Every bringup backend uses the `/dracomancer` namespace, so run only one bringup.
- The default shape mapping (`mapping_mode`) is the dual-arm shape mapping `dual_shape` (`shape` for the right arm only; `joint` and `dual_joint` for joint mapping). Enable DRAGON commands with `/dracomancer/enabled` (`std_msgs/Bool`; the startup default is `enabled:=false`), and check the state in the `enabled` field of `/dracomancer/shape/diagnostics`.
- When a physical Dracomancer controls a DRAGON in Gazebo, the shape controller can use the measured angles even if Dracomancer starts first. The `input_clock` field on `/dracomancer/shape/diagnostics` shows which clock was used to validate the measurement timestamp: `ros` for the controller's clock or `wall` for system time.
- The `status` field on `/dracomancer/shape/diagnostics` shows which robot model the controller is waiting for at startup. The force and torque margin monitor warns with `missing_inradius` once each time an available pair of margins is lost.
- `haptics.launch` does not start the Spinal bridge. Add `connect_fc:=true` to start it together.
- The default [hardware configuration](config/device/hardware.yaml) has `calibrated: false`, which disables servo actuation. A joint with only `zero_tick` is never actuated, but its measured angle is published on `joint_states` and `measured_joint_states` regardless of `calibrated`. Actuation requires `calibrated: true` and complete calibration and current and torque limits for every configured actuator.
- `bringup.launch` records all topics to `rosbags/` by default (disable with `record_bag:=false`).
- Plotting scripts write to `figures/yyyyMMdd_HHmmss_name_commitID/` by default. To keep results in Git, exclude each folder from `.gitignore`.
