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
| `urdf/` | CAD由来のURDF（参照用）と、表示・Gazebo で使う Xacro。全関節角ゼロで両腕を伸ばして真下に下ろし、手首（ID 6・16）は90°曲げて水平にし、手先（ID 7・17）を地面と平行にする |
| `meshes/` | CAD基部・左右共用の腕部品・左右別の手首部品のSTL |
| `config/model/` | 関節定義、CAD情報、関節対応表 |
| `config/device/` | 実機設定（`hardware.yaml`、サーボIDを含む）、Spinal通信・校正ファイルの指定（`bridge.yaml`）、ジョイスティック校正値と左右のグリッパの操作軸（`gripper.yaml`） |
| `config/control/` | 形状写像・操作の設定（`shape.yaml`）、DRAGON依存の可行性・安全閾値（`safety.yaml`） |
| `config/simulation/` | Gazeboのコントローラと接触壁の設定 |
| `config/visualization/` | RViz・PlotJugglerの表示設定 |
| `launch/` | 起動ファイル（機器側の`bringup`、遠隔操作一式の`teleop`、力覚の`haptics`、`shape_demo`、別PC表示用の`view`ほか）と起動構成図`system.svg` |
| `src/device/` | Spinal直結制御、計測プレビュー、両腕のサーボ監視、ジョイスティック入力・校正のC++ノード |
| `src/control/` | 出力排他と角速度制限のC++基礎機能 |
| `src/feasibility/` | 候補形状の可行性を評価するROSサービス |
| `src/safety/` | 力・トルク余裕のフィルタと監視 |
| `src/kinematics/` | 形状写像の求解・写像ヤコビアン・接触ヤコビアンなど計算負荷の大きい処理（pybind11拡張`retarget._kernel`） |
| `src/simulation/` | viewer／Gazeboの関節制御と壁接触プラグイン |
| `scripts/device/` | 関節操作GUIと中心線の表示 |
| `scripts/teleop/` | DRAGONの関節角・位置・姿勢の操作 |
| `scripts/haptics/` | 力覚フィードバック |
| `scripts/simulation/` | 地上デモの軌道、接触壁の設置、フラフープのRViz表示と接触ログ |
| `scripts/retarget/` | 写像の共通Pythonモジュール（URDF読み込み・設定検証・関節写像・接触入力・出力排他・回転変換） |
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
# DRAGONの地上形状操作デモ
roslaunch dracomancer shape_demo.launch
# DRAGONシミュレーションの遠隔操作：DRAGON（ワールドは worldtype で選ぶ）、Dracomancer（viewer）、操作一式
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false
roslaunch dracomancer bringup.launch
roslaunch dracomancer teleop.launch hardware:=false
# 接触壁と力覚フィードバック
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=contact_wall
roslaunch dracomancer teleop.launch hardware:=false enable_haptics:=true
# フラフープのコース（4つ）とRViz表示
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=hula_hoop
rosrun dracomancer scenario.py hoops _world:=hula_hoop
# 三人称（TPS）視点：GazeboのカメラがDRAGONを追い、スティック操作はカメラ基準
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false tps_mode:=true
roslaunch dracomancer teleop.launch hardware:=false tps_mode:=true
```

実機:

```bash
# 両腕の読み取り専用プレビュー（Khadas）と、同じROSマスタ上のDracomancer・DRAGONの表示
roslaunch dracomancer bringup.launch backend:=preview   # Khadas
roslaunch dracomancer view.launch                       # マスタPC
# 実機制御（校正済みの実機設定YAMLが必要）：機器側（Khadas）と操作一式
roslaunch dracomancer bringup.launch backend:=hardware config:=<校正済みYAML>
roslaunch dracomancer teleop.launch
# 力覚フィードバックも使う（パネルの HOLD 中だけ出力）
roslaunch dracomancer teleop.launch enable_haptics:=true
```

- 実機サーボの角度は、プレビュー（`backend:=preview`）・実機ドライバ（`backend:=hardware`）とも、サーボの計測値から各軸のゼロ点を引き、関節の回転方向と `2π/4096 rad/tick` を掛けて求める。ゼロ点は実機設定の `actuators/<関節名>/zero_tick`、未指定の軸は `2047 tick`。換算時の符号は右腕が ID 5 のみ負、左腕が ID 15 のみ正。
- `backend:=preview` では既定（`publish_measured:=true`）で、選択した腕の新鮮な実測角を `/dracomancer/measured_joint_states` に配信する。表示のみの場合は `publish_measured:=false` を指定する。両腕選択時は右腕・左腕の順に14軸をまとめる。配信元は実機ドライバとプレビューのどちらか一方にする。
- プレビューの起動時にSpinalの `get_board_info` が未登録または応答しない場合、ノードは応答を待って再試行する。選択した全ての腕のサーボ情報と最初の計測値が揃うと表示を開始する。
- `bringup.launch`（`hardware` / `preview`、`connect_fc=true`）は左右のSpinal生入力を `/dracomancer/joystick/raw/{right,left}` に配信する。校正YAMLが揃った側から、校正済み軸値とボタン状態を `/dracomancer/joystick/scaled/{right,left}` (`sensor_msgs/Joy`) に配信する。スティックを倒すとボタンが 10〜25 ms 程度だけ入ることがあるため、ボタンは 50 ms 続いた変化だけを反映する（decoder の `~button_debounce`）。`pose.launch` は右を位置、左を姿勢の操作に使う。ブリッジ以外の生入力を使う場合は `pose.launch calibrate_joysticks:=true` を指定する。
- `pose.launch` の既定では、右グリッパの TF に従って上下成分を含む並進速度を求める。Dracomancer の全関節が 0 rad のとき、右倒し（`axes[0] < 0`）はワールド +X、左倒し（`axes[0] > 0`）は −X、前倒し（`axes[1] > 0`）は −Z に移動する。TF や位置制限に使うオドメトリが古い場合は並進入力を保留する。カメラ基準の操作は `tps_mode:=true` で選べる（後述）。従来のワールド軸固定操作を使う場合は、`shape_config` のルートに `navigation_mode: legacy` を設定する。
- 既定（`tps_mode:=false`）では、右スティックを押している間はワールド −Z まわり（+Z 側から見て時計回り）、左スティックを押している間はワールド +Z まわりに yaw 操作できる。同時押しでは両ボタンの yaw 指令が相殺される。
- 左スティックの倒し操作は roll と pitch に使う。全関節 0 rad では右倒し（`axes[0] < 0`）がワールド +Y まわりの pitch、前倒し（`axes[1] > 0`）が −X まわりの roll。既定では左グリッパの TF で回転方向を求め、ワールド XY 平面に投影する。yaw は左右の押下だけで変わる。TF や左スティック入力が古い場合は倒し操作を保留し、オドメトリが古い場合は姿勢指令を保留する。従来のワールド軸固定の倒し操作は `shape_config` の `attitude_mode: legacy` で選べる。
- `tps_mode:=true`（三人称視点）では、Gazebo の GUI カメラが DRAGON を中心に保ち、左スティックで周囲を見回す。カメラの姿勢は `pose.launch` が起動する `aerial_robot_simulation` の `tps_camera` が計算し、TF `tps_camera` と `/dragon/tps_camera/pose` に配信する。Gazebo 側は DRAGON の bringup の `tps_mode:=true` で gzclient にプラグイン `tps_view` を読み込み、この姿勢に追従する。通信は ROS だけなので、`pose.launch` は Khadas など別の PC で起動してもよい。左右に倒すとカメラが左右に回り、前に倒すと見上げ、後ろに倒すと見下ろす。左スティックの押下で DRAGON の後方からの視点に戻る。押下（左の視点リセット、右の位置／姿勢の切り替え）は、スティックを中央付近（倒し量 25% 未満、`~press_tilt`）に戻したときだけ有効。
- `tps_mode:=true` の右スティックはカメラ基準で操作する。位置操作では、前倒しでカメラの視線方向（上下成分を含む）、左右倒しでカメラの左右に移動する。右スティックの押下で位置操作と姿勢操作を切り替え、状態を `/dracomancer/right_stick_attitude`（`std_msgs/Bool`、`true` が姿勢操作）に配信する。姿勢操作では、カメラから見て倒した方向へ機体を傾ける（roll・pitch）。このモードでは yaw は操作しない。カメラの TF が古い場合は入力を保留する。DRAGON の bringup と別に起動する場合は、Gazebo を表示する PC で `roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false tps_mode:=true`、Dracomancer 側で `roslaunch dracomancer pose.launch tps_mode:=true` を起動する。
- ジョイスティックの指令速度は、例えば `roslaunch dracomancer pose.launch linear_speed:=0.6 angular_speed:=0.8` で変更できる。`linear_speed` は上下を含む並進速度の上限、`angular_speed` は roll・pitch・yaw を合わせた回転速度の上限。どちらも正の有限値を指定する。省略時は設定ファイルとノード既定値を使用し、標準のグリッパ操作では並進 0.3 m/s（上下成分は 0.2 m/s）、回転 0.3 rad/s。位置と姿勢角の制限は引き続き適用される。
- 左の初回校正はブリッジ（`bringup.launch backend:=preview` など）起動中に `rosrun dracomancer joystick --calibrate _js_raw_topic:=/dracomancer/joystick/raw/left _yaml_path:="$HOME/.ros/dracomancer-joystick-left.yaml"` を実行する。画面の指示に従い、中央位置と可動範囲を計測すると保存して終了する。
- 両腕のブリッジ起動中は、rqt の `Plugins → aerial robot → Servo Monitor` で右腕・左腕の順にサーボを表示できる。読み取り専用の統合先は `/dracomancer/get_board_info` サービスと `/dracomancer/servo/states`、`/dracomancer/servo/torque_states` トピック。Wayland のプラグインがない環境では `QT_QPA_PLATFORM=xcb rqt` で起動する。
- サーボ本体を校正するときは、電流制御を停止して対象の関節を基準姿勢に置く。Servo Monitor で `Reference position (ticks)` を入力し、`arm` と `id` を確認して対象行の右クリックメニューから `joint calib` を選ぶ。Spinal は対象軸のトルク OFF を確認して書き込み、結果の角度と Homing Offset を返す。Position Control Mode では Homing Offset が ±1024 tick に制限されるため、範囲外の軸はホーンを回さずに、全関節0radの姿勢で Servo Monitor に表示される tick を `zero_tick` として実機設定に書けばよい（起動時に1回転以内の差は自動で補正）。
- `bringup.launch` は機器側（表示、実機ドライバまたはプレビュー、Spinal ブリッジ）だけを起動する。形状写像は `shape.launch`、スティック操作は `pose.launch`、力覚は `haptics.launch` を別に起動する（`teleop.launch` はこの3つをまとめて起動する）。実機ドライバとパネルは、`haptics.launch` が設定する `/dracomancer/haptic_feedback` に実行中に従う。`true` では力覚トルクをパネルの HOLD 中だけ出力し、`false` ではパネルの手動トルクを受け付ける。切り替わると出力中の関節はすべて停止する。この値は `haptics.launch` の終了後も残るため、手動トルクに戻すには `teleop.launch`（既定の `enable_haptics:=false`）を起動するか `rosparam set /dracomancer/haptic_feedback false` を実行する。
- `bringup.launch`の`backend:=preview`・`hardware`は既定でRVizと中心線を起動しない（同じPCで表示する場合は`rviz:=true`）。`view.launch` は、同じ ROS マスタ上の Dracomancer と DRAGON（`/dragon`）のモデルと中心線を、既存の `world` 座標系で1つの RViz に表示する。bringupはどのbackendでも名前空間`/dracomancer`を使うため、bringupは1つだけ起動する。
- Dracomancer の背中のベース形状の中心を `dracomancer_center` で示す。既定の `viewer`・`preview`・`hardware` ではこの中心が `world` の原点にあり、+X 側が右腕、−X 側が左腕、+Z が上。`mount_height` は背中の中心の高さを指定する。Gazebo の既定は床とのクリアランスを確保するため 1.0 m。
- `view.launch` と `shape_demo.launch` は `dracomancer_dragon.rviz` を共用する。地上デモでは比較用に DRAGON の表示位置を固定し、正規化した中心線も表示する。
- 形状写像（`mapping_mode`）の既定は両腕の形状ベース`dual_shape`（右腕のみは`shape`、関節対応は`joint`・`dual_joint`）。DRAGONへの指令は`/dracomancer/enabled`（`std_msgs/Bool`、起動時の既定は`shape.launch`の`enabled:=false`）で有効化し、`/dracomancer/shape/diagnostics`の`enabled`で状態を確認する。
- 両腕写像（`dual_shape`・`dual_joint`）では、右腕が DRAGON の +x 側（FC 軸、link3・link4 側）、左腕が −x 側（link1・link2 側）に対応する。人の姿勢を矢状面で鏡映して対応させるため、左右対称な姿勢では従来と同じ形状になり、片腕の動きは反対側の半身を動かす。腕を下ろした向きは +y に対応し、`shape.yaml` の `dual_human_alignment` で設定する（実機・シミュレーション共通）。
- 実機 Dracomancer と Gazebo の DRAGON を併用する場合、Dracomancer の起動が先でも形状制御に実測角を渡せる。`/dracomancer/shape/diagnostics` の `input_clock` は実測のタイムスタンプを `ros`（制御と同じ時計）または `wall`（実時刻）で確認したことを示す。
- モデルの起動待ちは `/dracomancer/shape/diagnostics` の `status` に表示される。力・トルク余裕の監視は、受信できていた余裕値が途絶えたときに一度 `missing_inradius` を警告する。
- フラフープのコース（`worldtype:=hula_hoop`、`aerial_robot_simulation/gazebo_model/world/hula_hoop.world`）は①〜④を順に通る。①は傾きなし、②はpitch 45°、③は傾きのない水平（他より1m高い z=2m）、④はyaw 45°で、傾けたフープ1つで1軸の姿勢を評価する。`rosrun dracomancer scenario.py hoops _world:=hula_hoop` は、ワールドファイルから読んだフープを `/hula_hoop/markers` に配信して `dracomancer_dragon.rviz`（`view.launch`）に表示する。各フープの接触は `/hula_hoop/<hoop>/contacts`（`gazebo_msgs/ContactsState`）に配信され、接触の開始・終了（相手のコリジョン名、継続時間、最大力）をログに出す。記録は `rosbag record` で行う。DRAGONのbringupだけで使う場合は `roslaunch dragon bringup.launch real_machine:=false simulation:=true worldtype:=hula_hoop` と `rosrun dracomancer scenario.py hoops _world:=hula_hoop` を起動する。`view.launch` の初期視点ではフープがカメラの背後にあるため、RVizで視点を回して表示する。
- 既定の[実機設定](config/device/hardware.yaml)は `calibrated: false` で、サーボ駆動を無効にしている。`zero_tick` だけを書いた軸は駆動せず、計測角を `joint_states`・`measured_joint_states` に配信する（`calibrated` の値によらない）。実機駆動には、`calibrated: true` にして使用する軸の校正値と電流・トルク上限を一式設定する。
- 作図スクリプトの既定出力先は`figures/yyyyMMdd_HHmmss_名前_commitID/`。保存する成果物はフォルダごとに`.gitignore`の除外対象から外す。

#### Launch 引数

設定ファイルのパスは Dracomancer パッケージからの相対表記です。実際の既定値にはパッケージの絶対パスが展開されます。

| Launch | 用途 | 引数と既定値 |
| --- | --- | --- |
| `bringup.launch` | 構成と名前空間 | `backend=viewer`（`viewer` / `gazebo` / `hardware` / `preview`）、`robot_ns=dracomancer` |
| `bringup.launch` | 表示 | `rviz` は `viewer` と `gazebo` で有効、`centerline` は `rviz` に従う。`panel=true`（`preview` では起動しない）、`gui=true`（Gazebo）、`mount_height` は背中の中心の高さ（Gazebo では 1.0 m、ほかは 0.0 m） |
| `bringup.launch` | Spinal と実測 | `config=config/device/hardware.yaml`、`spinal_ns=/dracomancer`（1つの Spinal の2つの UART で左右の腕を扱う）、`connect_fc=true`（`hardware` と `preview` で Spinal ブリッジ・サーボモニタ・ジョイスティック変換を起動）、`fc_serial_port=/dev/ttyUSB0`、`bridge_config=config/device/bridge.yaml`（通信速度・左右の校正 YAML）、`both_arm=true`（`preview` で両腕を読む。`false` で右腕のみ）、`publish_measured=true`（`preview`） |
| `pose.launch` | ジョイスティックの指令速度 | `linear_speed`（m/s）、`angular_speed`（rad/s）。既定は両方とも空欄で、設定済みの速度を使用 |
| `view.launch` | Dracomancer と DRAGON の同時表示 | `robot_ns=dracomancer`（Dracomancer の名前空間）、`centerline=true`（両方の中心線） |
| `pose.launch` | 操作入力と名前空間 | `device_ns=dracomancer`（Dracomancer）、`robot_ns=dragon`（DRAGON）、`input_ns=/<device_ns>`（ジョイスティック）、`calibrate_joysticks=false`（生入力から校正済み入力を配信） |
| `pose.launch` | 位置・姿勢操作 | `tps_mode=false`（グリッパ基準の並進と回転。`true` はカメラ基準で、三人称カメラ `tps_camera` も起動）、`enable_position_control=true`（位置・姿勢の両方）、`anchor_mode=mid`（形状変化時に位置を保つ DRAGON の点。`tail` / `none`。単腕写像では `none`）、`shape_config=config/control/shape.yaml` |
| `shape.launch` | 対象と写像 | `robot_ns=dracomancer`、`target_ns=dragon`、`shape_config=config/control/shape.yaml`、`mapping_mode=dual_shape`（`shape` / `joint` / `dual_joint` も可）、`hardware=true`（実機入力。関節対応モードに校正を要求） |
| `shape.launch` | 指令と安全監視 | `enabled=false`、`publish_joints_only_when_hovering=true`、`enable_feasibility_gate=true`、`enable_volume_radius_monitor=true`（フィルタと監視を起動） |
| `shape_demo.launch` | 地上デモ | `gui=true`、`rviz=true`、`motion=false`（手動。`true` / `sine` は正弦波、`natural` は固定シードの軌道）、`geometry_only=false`、`mapping_mode=dual_shape`、`shape_config=config/control/shape.yaml` |
| `teleop.launch` | 遠隔操作一式 | `hardware=true`（実機 Dracomancer の入力。viewer・gazebo では `false`）、`mapping_mode=dual_shape`、`shape_config=config/control/shape.yaml`、`enabled=false`、`enable_position_control=true`、`tps_mode=false`、`enable_haptics=false`。`anchor_mode` は両腕写像で `mid`・それ以外で `none` |
| `haptics.launch` | 力覚 | `robot_ns=dracomancer`、`target_ns=dragon`、`mapping_mode=dual_shape`、`anchor_mode` は両腕写像で `mid`・それ以外で `none`、`shape_config=config/control/shape.yaml`、`hardware=true`（トルクを実機ドライバの力覚入力へ送る）、`enable_haptics=true`（力覚ノードを起動し、`/<robot_ns>/haptic_feedback` を設定する） |

| 削減した用途 | 現在の指定方法 |
| --- | --- |
| ブリッジの `serial_baud` / `fc_serial_baud`、左右の `*_joystick_calibration` | `bridge_config` に YAML を渡す。キーは `rosserial_server/baud` と `joystick/decoder_{right,left}/yaml_path` |
| `pose.launch` の `js_scaled_topic`、`left_js_scaled_topic`、`js_raw_topic`、`left_js_raw_topic`、`imu_topic` と左右の校正 YAML | 標準トピックは `input_ns` から決まる。別名は ROS の remap を使う。生入力に独自の校正 YAML を使う場合は `joystick` ノードを個別に起動する |
| `bringup.launch` の `start_control`、`enabled`、`mapping_mode`、`shape_config`、`target_ns` | `bringup.launch` は機器側だけを起動する。形状写像は `shape.launch`（同名の引数）を別に起動する |
| `bringup.launch` の `enable_position_control`、`viewmode`、`anchor_mode`、`linear_speed`、`angular_speed` | `pose.launch`（同名の引数）を別に起動する。`viewmode:=tps` は `tps_mode:=true` |
| `viewmode`（`pose.launch`、`haptics.launch`、DRAGON の `bringup.launch`） | `tps_mode`（`true` で三人称視点） |
| 旧 `haptics.launch`（シミュレーション・機器側・操作一式） | DRAGON は `dragon bringup.launch`（接触壁は `worldtype:=contact_wall`、フラフープは `worldtype:=hula_hoop`）、Dracomancer は `bringup.launch`、操作は `teleop.launch` で起動する。フラフープの RViz 表示は `scenario.py hoops` を個別に起動する |
| `include/feedback.launch`、`bringup.launch` の `enable_haptics` | `haptics.launch` に統合した。実機ドライバとパネルは `/dracomancer/haptic_feedback` に実行中に従う |
| `assembly`（`bringup.launch`、`shape_demo.launch`）、`use_contact_wrench`（`shape.launch`、旧 `haptics.launch`） | 廃止した（常に標準の Xacro モデル、接触力は可否判定に使わない）。接触力を使う場合は `control_shape.py` の私有パラメータ `~use_contact_wrench` を指定する |
| `dual_spinal`、`arm` | 1つの Spinal の2つの UART で両腕を扱う構成に固定した。プレビューの腕は `both_arm` で選ぶ（左腕のみは廃止） |
| `bridge.launch`（Spinal 接続のみ） | `bringup.launch` に統合した。`backend:=hardware` または `backend:=preview` で `connect_fc=true`（既定）のとき起動する。引数 `serial_port` は `fc_serial_port` |
| `bringup.launch` の `record_bag`、`bag_dir`、`bag_name` | 自動記録は廃止した。記録する場合は `rosbag record` を別に起動する |
| `bringup.launch` の `enable_feasibility_gate`、`enable_volume_radius_monitor`、`publish_joints_only_when_hovering` と `enable_joint_angle_control` | 必要な `shape.launch` や `pose.launch` を別に起動する。`shape.launch` は形状制御を起動し、最初の指令は `enabled` で切り替える |
| `enable_fc_min_lowpass` と `enable_shape_safety` | 標準起動ではフィルタと監視を `enable_volume_radius_monitor` でまとめて切り替える。監視ノード単体には `enable_shape_safety` 私有パラメータを指定できる |
| デモの `motion_pattern`、`motion_seed`、`panel`、`display_gap` とシミュレーションの `torso_point` | `motion` で軌道を選ぶ。シードを指定する場合は `motion:=false rviz:=false` で起動し、`rosrun dracomancer scenario.py motion _pattern:=natural _seed:=<整数>` を使う。パネルは RViz 有効かつ手動のときに起動し、表示間隔は 2 m。独自の胴体基準点は `shape_config` の `shape.torso_point` に記載する |
| `view.launch` の `backend` | 表示元は `robot_ns` で指定する |

## English

### Overview

Dracomancer is a dual-arm operator interface for teleoperating DRAGON, a multilinked aerial robot.
Each arm has seven XM430-W350-R servos; joint angles are measured and torques are output through Spinal (direct RS485).
The operator's arm shape is mapped to DRAGON's shape, with a feasibility-based shape gate and haptic feedback.
It supports an RViz preview and Gazebo simulation. The default namespace is `/dracomancer`. The master's thesis is the reference for the control theory.

### Directory structure

| Path | Contents |
| --- | --- |
| `urdf/` | CAD-exported URDF (reference) and the Xacro used for display and Gazebo. At zero joint angles, both arms extend straight down in the upright mount, with the wrists (IDs 6 and 16) bent 90 degrees to horizontal and the hands (IDs 7 and 17) parallel to the ground |
| `meshes/` | STL meshes: CAD base, arm parts shared by both sides, and side-specific wrist parts |
| `config/model/` | Joint definitions, CAD data, and joint mapping table |
| `config/device/` | Hardware configuration (`hardware.yaml`, including servo IDs), Spinal link and calibration file settings (`bridge.yaml`), joystick calibration and gripper stick axes (`gripper.yaml`) |
| `config/control/` | Shape mapping and teleoperation settings (`shape.yaml`), DRAGON-dependent feasibility and safety thresholds (`safety.yaml`) |
| `config/simulation/` | Gazebo controllers and contact wall settings |
| `config/visualization/` | RViz and PlotJuggler layouts |
| `launch/` | Launch files (`bringup` for the device, `teleop` for the teleoperation set, `haptics` for force feedback, `shape_demo`, `view` for a remote display, and others) and the launch diagram `system.svg` |
| `src/device/` | C++ nodes for direct Spinal control, measurement preview, dual-arm servo monitoring, and joystick input and calibration |
| `src/control/` | C++ core: output ownership and joint rate limits |
| `src/feasibility/` | ROS service that evaluates the feasibility of candidate shapes |
| `src/safety/` | Force and torque margin filtering and monitoring |
| `src/kinematics/` | Heavy numerics: shape solve, mapping Jacobian, and contact Jacobian (pybind11 extension `retarget._kernel`) |
| `src/simulation/` | Viewer/Gazebo joint control backend and wall contact plugin |
| `scripts/device/` | Joint panel GUI and centerline visualization |
| `scripts/teleop/` | DRAGON joint, position, and attitude control |
| `scripts/haptics/` | Haptic feedback |
| `scripts/simulation/` | Ground demo trajectories, contact wall setup, and hula-hoop RViz display and contact logs |
| `scripts/retarget/` | Shared Python retargeting module (URDF parsing, configuration checks, joint mapping, contact inputs, output ownership, rotations) |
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
# Ground-based DRAGON shape demo
roslaunch dracomancer shape_demo.launch
# Teleoperating the DRAGON simulation: DRAGON (choose the world with worldtype), Dracomancer (viewer), and the control set
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false
roslaunch dracomancer bringup.launch
roslaunch dracomancer teleop.launch hardware:=false
# Contact wall with force feedback
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=contact_wall
roslaunch dracomancer teleop.launch hardware:=false enable_haptics:=true
# Hula-hoop course (four hoops) with the RViz display
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false worldtype:=hula_hoop
rosrun dracomancer scenario.py hoops _world:=hula_hoop
# Third-person (TPS) view: the Gazebo camera follows DRAGON and the sticks act relative to it
roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false tps_mode:=true
roslaunch dracomancer teleop.launch hardware:=false tps_mode:=true
```

Hardware:

```bash
# Read-only preview (Khadas) and a combined Dracomancer and DRAGON display on the same ROS master
roslaunch dracomancer bringup.launch backend:=preview   # Khadas
roslaunch dracomancer view.launch                       # master PC
# Hardware control (requires a calibrated hardware YAML): the device side (Khadas) and the control set
roslaunch dracomancer bringup.launch backend:=hardware config:=<calibrated YAML>
roslaunch dracomancer teleop.launch
# With force feedback (output only while the panel HOLD is pressed)
roslaunch dracomancer teleop.launch enable_haptics:=true
```

- Both the preview (`backend:=preview`) and the hardware driver (`backend:=hardware`) compute real servo angles by subtracting each joint's zero from the servo reading and applying the joint direction and `2π/4096 rad/tick`. The zero is `actuators/<joint>/zero_tick` in the hardware configuration, or `2047 ticks` if unset. The right-arm sign is negative only for ID 5. The left-arm sign is positive only for ID 15.
- With `backend:=preview`, the preview publishes fresh measured angles for the selected arms on `/dracomancer/measured_joint_states` by default (`publish_measured:=true`). Set `publish_measured:=false` to view only. When both arms are selected, one message contains all 14 joints, right arm first. Run either the hardware driver or the preview as the sole publisher on this topic.
- If Spinal's `get_board_info` service is unavailable or fails to respond at startup, the preview waits and retries. The display starts once it has servo information and the first measurements for every selected arm.
- `bringup.launch` (`hardware` / `preview` with `connect_fc=true`) publishes the raw Spinal inputs to `/dracomancer/joystick/raw/{right,left}`. When each side's calibration YAML is available, it publishes calibrated axes and button state to `/dracomancer/joystick/scaled/{right,left}` (`sensor_msgs/Joy`). Tilting a stick can trigger its button for about 10-25 ms, so the button follows only changes that last 50 ms (the decoder's `~button_debounce`). `pose.launch` uses the right stick for position and the left stick for attitude. For a raw source outside the bridge, use `pose.launch calibrate_joysticks:=true`.
- By default, `pose.launch` uses the right gripper TF for three-dimensional translation. With all Dracomancer joints at 0 rad, right (`axes[0] < 0`) commands world +X, left (`axes[0] > 0`) commands −X, and forward (`axes[1] > 0`) commands −Z. Translation is held when the TF or the odometry used for position limits is stale. Set `tps_mode:=true` for camera-relative control (see below). For fixed world-axis control, set `navigation_mode: legacy` at the top level of `shape_config`.
- By default (`tps_mode:=false`), hold the right stick button to yaw about world −Z (clockwise when viewed from above), or hold the left stick button to yaw about world +Z. Holding both cancels the buttons' yaw commands.
- The left stick controls roll and pitch. At 0 rad for all joints, right (`axes[0] < 0`) commands pitch about world +Y and forward (`axes[1] > 0`) commands roll about −X. By default the controller uses the left gripper TF and projects the rotation direction onto the world XY plane. Only the stick buttons change yaw. Stale gripper TF or left stick input holds the tilt command, and stale odometry holds attitude commands. Set `attitude_mode: legacy` in `shape_config` for fixed world-axis tilt control.
- With `tps_mode:=true` (third-person view), the Gazebo GUI camera keeps DRAGON centered, and the left stick looks around it. `tps_camera` in `aerial_robot_simulation`, started by `pose.launch`, computes the camera pose and publishes it as TF frame `tps_camera` and on `/dragon/tps_camera/pose`. With `tps_mode:=true`, DRAGON's bringup loads the `tps_view` plugin into gzclient, which follows that pose. Only ROS carries the pose, so `pose.launch` may run on another machine such as the Khadas. Left and right turn the camera, forward looks up, and back looks down. Pressing the left stick resets the view to behind DRAGON. Presses (left: view reset, right: position/attitude switch) count only with the stick near the center (below 25% tilt, `~press_tilt`).
- With `tps_mode:=true`, the right stick acts relative to the camera. In position control, forward moves along the camera's line of sight (including its vertical component), and left and right move to the camera's left and right. Pressing the right stick switches between position and attitude control and publishes the state on `/dracomancer/right_stick_attitude` (`std_msgs/Bool`, `true` for attitude). In attitude control, the stick tilts DRAGON toward the stick direction as seen from the camera (roll and pitch). Yaw is not controlled in this mode. Input is held when the camera TF is stale. To launch DRAGON separately, run `roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false tps_mode:=true` on the PC that shows Gazebo and `roslaunch dracomancer pose.launch tps_mode:=true` on the Dracomancer side.
- To change joystick command speeds, run `roslaunch dracomancer pose.launch linear_speed:=0.6 angular_speed:=0.8`, for example. `linear_speed` caps translation in three dimensions, and `angular_speed` caps the combined roll, pitch, and yaw rate. Both values must be positive and finite. Omitted arguments use the configuration and node defaults. The stock gripper settings are 0.3 m/s for translation with a 0.2 m/s vertical component cap, and 0.3 rad/s for rotation. Position and attitude limits still apply.
- For first-time left-stick calibration, run `rosrun dracomancer joystick --calibrate _js_raw_topic:=/dracomancer/joystick/raw/left _yaml_path:="$HOME/.ros/dracomancer-joystick-left.yaml"` with the bridge running (e.g. `bringup.launch backend:=preview`). Follow the prompts to measure the center and full travel. The command saves the calibration and exits.
- With the dual-arm bridge running, open `Plugins → aerial robot → Servo Monitor` in rqt to display the right arm followed by the left. The read-only aggregate interface provides the `/dracomancer/get_board_info` service and the `/dracomancer/servo/states` and `/dracomancer/servo/torque_states` topics. Use `QT_QPA_PLATFORM=xcb rqt` if the Wayland plugin is unavailable.
- To calibrate a servo, stop current control and place the joint at its reference pose. Enter `Reference position (ticks)`, check the `arm` and `id`, and choose `joint calib` from the row's context menu. Spinal verifies torque is off on that servo, writes the calibration, and returns the resulting position and Homing Offset. In Position Control Mode the Homing Offset is limited to ±1024 ticks. For a joint outside that range, you do not need to turn the servo horn: put all joints at 0 rad and write the tick shown in the Servo Monitor to the hardware configuration as `zero_tick`. Whole-turn differences are resolved at startup.
- `bringup.launch` starts only the device side (display, hardware driver or preview, and Spinal bridge). Start `shape.launch` for shape mapping, `pose.launch` for stick control, and `haptics.launch` for force feedback separately (`teleop.launch` starts the three together). The hardware driver and the panel follow `/dracomancer/haptic_feedback`, set by `haptics.launch`, at runtime: `true` outputs the haptic torque only while the panel HOLD is pressed, and `false` accepts the manual panel torque. Switching stops every joint's output. The value remains after `haptics.launch` exits; to return to manual torque, start `teleop.launch` (default `enable_haptics:=false`) or run `rosparam set /dracomancer/haptic_feedback false`.
- With `backend:=preview` or `hardware`, `bringup.launch` does not start RViz or the centerline by default (add `rviz:=true` to show them on the same PC). `view.launch` displays Dracomancer and DRAGON (`/dragon`) and their centerlines in one RViz using the existing `world` transforms from the same ROS master. Every bringup backend uses the `/dracomancer` namespace, so run only one bringup.
- The `dracomancer_center` frame marks the center of the back plate. By default, `viewer`, `preview`, and `hardware` place it at the `world` origin, with the right arm on the +X side, the left arm on the −X side, and +Z pointing up. `mount_height` sets the height of the back center. Gazebo defaults to 1.0 m for ground clearance.
- `view.launch` and `shape_demo.launch` share `dracomancer_dragon.rviz`. The ground demo fixes DRAGON's display position for comparison and also shows the normalized centerlines.
- The default shape mapping (`mapping_mode`) is the dual-arm shape mapping `dual_shape` (`shape` for the right arm only; `joint` and `dual_joint` for joint mapping). Enable DRAGON commands with `/dracomancer/enabled` (`std_msgs/Bool`; the startup default is `enabled:=false` in `shape.launch`), and check the state in the `enabled` field of `/dracomancer/shape/diagnostics`.
- In dual-arm mapping (`dual_shape`, `dual_joint`), the right arm corresponds to DRAGON's +x side (FC axes, link3/link4 side) and the left arm to the -x side (link1/link2 side). The operator's posture is mirrored across the sagittal plane, so symmetric postures give the same shape as before, and each arm moves the opposite half. Arms hanging down correspond to +y, set by `dual_human_alignment` in `shape.yaml` (shared by hardware and simulation).
- When a physical Dracomancer controls a DRAGON in Gazebo, the shape controller can use the measured angles even if Dracomancer starts first. The `input_clock` field on `/dracomancer/shape/diagnostics` shows which clock was used to validate the measurement timestamp: `ros` for the controller's clock or `wall` for system time.
- The `status` field on `/dracomancer/shape/diagnostics` shows which robot model the controller is waiting for at startup. The force and torque margin monitor warns with `missing_inradius` once each time an available pair of margins is lost.
- The hula-hoop course (`worldtype:=hula_hoop`, `aerial_robot_simulation/gazebo_model/world/hula_hoop.world`) is flown through hoops 1 to 4 in order. Hoop 1 is not tilted, hoop 2 is pitched by 45 degrees, hoop 3 is horizontal without tilt (1 m higher, at z = 2 m), and hoop 4 is yawed by 45 degrees, so each tilted hoop evaluates one attitude axis. `rosrun dracomancer scenario.py hoops _world:=hula_hoop` reads the hoops from the world file, publishes them on `/hula_hoop/markers`, and shows them in `dracomancer_dragon.rviz` (`view.launch`). Each hoop publishes its contacts on `/hula_hoop/<hoop>/contacts` (`gazebo_msgs/ContactsState`), and the node logs the start and end of each contact (colliding collision names, duration, peak force). Record them with `rosbag record`. To use the course with DRAGON's bringup alone, run `roslaunch dragon bringup.launch real_machine:=false simulation:=true worldtype:=hula_hoop` and `rosrun dracomancer scenario.py hoops _world:=hula_hoop`. The hoops are behind the initial camera of `view.launch`; rotate the RViz view to see them.
- The default [hardware configuration](config/device/hardware.yaml) has `calibrated: false`, which disables servo actuation. A joint with only `zero_tick` is never actuated, but its measured angle is published on `joint_states` and `measured_joint_states` regardless of `calibrated`. Actuation requires `calibrated: true` and complete calibration and current and torque limits for every configured actuator.
- Plotting scripts write to `figures/yyyyMMdd_HHmmss_name_commitID/` by default. To keep results in Git, exclude each folder from `.gitignore`.

#### Launch arguments

Configuration paths below are relative to the Dracomancer package. The launch defaults resolve them to absolute package paths.

| Launch | Use | Arguments and defaults |
| --- | --- | --- |
| `bringup.launch` | Setup and namespaces | `backend=viewer` (`viewer` / `gazebo` / `hardware` / `preview`), `robot_ns=dracomancer` |
| `bringup.launch` | Display | `rviz` defaults on for `viewer` and `gazebo`. `centerline` follows `rviz`. `panel=true` (skipped in `preview`), `gui=true` (Gazebo), `mount_height` sets the back center height (1.0 m in Gazebo, 0.0 m elsewhere) |
| `bringup.launch` | Spinal and measurements | `config=config/device/hardware.yaml`, `spinal_ns=/dracomancer` (one Spinal drives both arms through two UART ports), `connect_fc=true` (starts the Spinal bridge, servo monitor, and joystick decoders for `hardware` and `preview`), `fc_serial_port=/dev/ttyUSB0`, `bridge_config=config/device/bridge.yaml` (baud and calibration paths), `both_arm=true` (preview reads both arms; `false` reads the right arm only), `publish_measured=true` for preview |
| `pose.launch` | Joystick command speeds | `linear_speed` (m/s), `angular_speed` (rad/s). Both default to empty and use the configured speeds |
| `view.launch` | Combined Dracomancer and DRAGON display | `robot_ns=dracomancer` (Dracomancer namespace), `centerline=true` (both centerlines) |
| `pose.launch` | Input and namespaces | `device_ns=dracomancer`, `robot_ns=dragon`, `input_ns=/<device_ns>` (joysticks), `calibrate_joysticks=false` (publish calibrated input from raw input) |
| `pose.launch` | Position and attitude control | `tps_mode=false` (gripper-relative translation and rotation. `true` selects camera-relative control and starts the third-person camera `tps_camera`), `enable_position_control=true` (both position and attitude), `anchor_mode=mid` (the point of DRAGON kept in place while its shape changes: `tail` / `none`; use `none` for single-arm mappings), `shape_config=config/control/shape.yaml` |
| `shape.launch` | Target and mapping | `robot_ns=dracomancer`, `target_ns=dragon`, `shape_config=config/control/shape.yaml`, `mapping_mode=dual_shape` (`shape` / `joint` / `dual_joint` are also supported), `hardware=true` (hardware input, requires calibration for joint mapping) |
| `shape.launch` | Commands and safety monitor | `enabled=false`, `publish_joints_only_when_hovering=true`, `enable_feasibility_gate=true`, `enable_volume_radius_monitor=true` (filter and monitor) |
| `shape_demo.launch` | Ground demo | `gui=true`, `rviz=true`, `motion=false` (manual. `true` / `sine` select a sine wave, `natural` selects a seeded trajectory), `geometry_only=false`, `mapping_mode=dual_shape`, `shape_config=config/control/shape.yaml` |
| `teleop.launch` | Teleoperation set | `hardware=true` (real Dracomancer input; `false` for viewer and gazebo), `mapping_mode=dual_shape`, `shape_config=config/control/shape.yaml`, `enabled=false`, `enable_position_control=true`, `tps_mode=false`, `enable_haptics=false`. `anchor_mode` is `mid` for dual mapping and `none` otherwise |
| `haptics.launch` | Force feedback | `robot_ns=dracomancer`, `target_ns=dragon`, `mapping_mode=dual_shape`, `anchor_mode` defaults to `mid` for dual mapping and `none` otherwise, `shape_config=config/control/shape.yaml`, `hardware=true` (sends the torque to the driver's haptic input), `enable_haptics=true` (starts the feedback node and sets `/<robot_ns>/haptic_feedback`) |

`bridge.launch` has been merged into `bringup.launch`: the bridge starts with `backend:=hardware` or `backend:=preview` while `connect_fc=true` (default), and its `serial_port` argument is now `fc_serial_port`. For custom baud and calibration paths, set `bridge_config` to a YAML with `rosserial_server/baud` and `joystick/decoder_{right,left}/yaml_path`. Set `input_ns` for standard pose inputs in another namespace and use ROS remaps for individual topic names. `bringup.launch` now starts only the device side: its `start_control`, `enabled`, `mapping_mode`, `shape_config`, and `target_ns` moved to `shape.launch`, and `enable_position_control`, `anchor_mode`, `linear_speed`, and `angular_speed` moved to `pose.launch`. `viewmode:=tps` is now `tps_mode:=true` (also in DRAGON's bringup). The old `haptics.launch` (simulation, device, and control set) is replaced by DRAGON's `bringup.launch` (`worldtype:=contact_wall` for the contact wall, `worldtype:=hula_hoop` for the hoops; run `scenario.py hoops` for their RViz display), `bringup.launch`, and `teleop.launch`. `include/feedback.launch` and `bringup.launch`'s `enable_haptics` were merged into the new `haptics.launch`, and the driver and the panel follow `/dracomancer/haptic_feedback` at runtime. `assembly` and `use_contact_wrench` were removed (the standard Xacro model is always used, and contact wrenches are not used for feasibility unless the private parameter `~use_contact_wrench` of `control_shape.py` is set). `dual_spinal` and `arm` were removed: one Spinal drives both arms through two UART ports, and `both_arm` selects the preview arms (left-only preview was dropped). Use `enable_volume_radius_monitor` to switch the margin filter and monitor together. For a custom torso point, set `shape.torso_point` in `shape_config`. `bringup.launch` no longer records rosbags (`record_bag`, `bag_dir`, and `bag_name` were removed); run `rosbag record` separately when needed.
