# Dracomancer

XM430-W350-Rを用いるDracomancerのCADモデル、STL、角度・トルクGUI、Spinal UART/RS485直結制御、
DRAGONの形状操作を収録するCatkinパッケージ。標準名前空間は`/dracomancer`。
旧実装は、独立したROSパッケージも含めてこのパッケージに統合した。
制御理論は修士論文を正本とする。

Dracomancer is a dual-arm interface for DRAGON teleoperation. It uses XM430-W350-R servos and supports Spinal RS485, RViz preview, and Gazebo simulation.

[起動構成図 / Launch diagram](launch/system.svg)

```bash
catkin build spinal dracomancer
source devel/setup.bash

# RVizと角度スライダ / Viewer and joint sliders
roslaunch dracomancer bringup.launch
# Dracomancerの角度・トルク操作 / Gazebo position and torque control
roslaunch dracomancer bringup.launch backend:=gazebo
# DRAGONの地上形状操作デモ / Ground-based DRAGON shape demo
roslaunch dracomancer shape_demo.launch
# 実機の読み取りプレビュー / Read-only hardware preview
roslaunch dracomancer bringup.launch backend:=preview
```

プレビューは既定で両腕の最初の計測からサーボ角を表示する。実機制御は`backend:=hardware config:=<校正済みYAML>`で起動する。
既定の[実機設定](config/device/hardware.yaml)は`calibrated: false`かつ空の関節対応表で、サーボを駆動しない。
The preview displays both arms from the first complete sample. For hardware control, start with `backend:=hardware config:=<calibrated YAML>`.
The default hardware configuration has actuation disabled.

| 場所 | 内容 |
|---|---|
| `urdf/dracomancer.urdf`、`urdf/dracomancer.urdf.xacro` | CAD基準URDFと標準・CAD表示共通のXacro。固定ジョイントで肩を上向きに配置 / CAD export and shared Xacro for standard and assembly views |
| `meshes/` | CAD基部・左右共用の腕部品・左右別の手首部品を収めるSTL 10点 |
| [`config/`](config/) | 関節、実機校正、制御、可視化、実験の設定 / Model, calibration, control, visualization, and experiment settings |
| `src/device/` | Spinal直結、計測プレビュー、ジョイスティック入力・校正のC++ノード / Native device I/O, preview, and joystick calibration |
| `scripts/device/` | 関節操作GUIと中心線の表示 / Joint panel and centerline visualization |
| `scripts/teleop/` | DRAGONの関節角・位置・姿勢の操作 |
| `scripts/haptics/` | 力覚フィードバック |
| `src/safety/` | 力・トルク余裕のフィルタと監視 / Force and torque margin filtering and monitoring |
| `scripts/simulation/` | 地上デモの軌道と接触壁の設置 / Demo trajectories and wall setup |
| `src/control/` | 出力排他、回転演算、角速度制限 / Output ownership, rotation math, and joint rate limits |
| `scripts/control/` | 形態写像と接触計算、C++基礎機能へのバインディング / Shape mapping, contact calculations, and native bindings |
| `src/feasibility/` | 候補形態の可行性を評価するROSサービス |
| `src/kinematics/` | 順運動学と中心線サンプリングのPython拡張 |
| `src/simulation/` | viewer／Gazeboの関節制御と壁接触プラグイン / Joint control backend and Gazebo wall contact plugin |
| `figures/scripts/` | オフラインの作図スクリプト |
| `figures/YYYYMMDD_HHMMSS_名前/` | 保存対象の図・CSV・集計・録画 |
| `rosbags/YYYYMMDD_HHMMSS_名前.bag` | ローカルのROS bag記録 |

## 保存済みの実験結果

フォルダ名の日時にはデータの取得日時を使う。取得日時を確認できなかったものは、表に記載した日時を使った。

| フォルダ | 内容 | 日時の根拠 |
|---|---|---|
| [`20260630_225241_fc_thresholds_4096grid`](figures/20260630_225241_fc_thresholds_4096grid/) | 旧計算による4096形状の力・トルク余裕 | 最初のSVGの作成日時 |
| [`20260706_175417_shape_test`](figures/20260706_175417_shape_test/) | 形状操作試験の図・PDF・集計 | ROS bag名 |
| [`20260708_151650_joint_angles_mapping`](figures/20260708_151650_joint_angles_mapping/) | 関節写像と位置の図・集計 | ROS bag名 |
| [`20260708_185555_rsj2026_test`](figures/20260708_185555_rsj2026_test/) | RSJ 2026向けの解析図 | ROS bag名 |
| [`20260724_153451_fc_thresholds_4096grid_signed`](figures/20260724_153451_fc_thresholds_4096grid_signed/) | 符号付き計算による4096形状の力・トルク余裕 | 最初のSVGの作成日時 |
| [`20261127_144120_shape_demo`](figures/20261127_144120_shape_demo/) | 両腕の形状マッピングデモの録画2本 | 1本目のGit登録日時 |

`figures/20260621_223025_fc_experiment/`の集計に対応する記録は`rosbags/20260621_223025_fc_sweep.bag`。bag内の時刻はシミュレーション時刻のため、内容が一致するコピー元bagの最終書き込み時刻を使った。用途名が付いていなかったbagには`recording`を付けた。

ログ・bag・再生成した図は一時生成物として扱う。再生成先には`figures/`内の別フォルダか外部の結果保存先を指定する。
Gitで保存する成果物はフォルダごとに`.gitignore`の除外対象から外す。
