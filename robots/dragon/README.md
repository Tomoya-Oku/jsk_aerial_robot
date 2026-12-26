# DRAGON: 

**Definiation**: A Dual-Rotor-Embedded Multilink Robot With the Ability of Multi-Degree-of-Freedom Aerial Transformation 

<img src="images/dragon_clip.jpg" width="410" height="300"> <a href="https://www.youtube.com/embed/ZDYU22qNI_Q" target="_blank"><img src="http://img.youtube.com/vi/ZDYU22qNI_Q/0.jpg"  alt="euroc" width="400" height="300" border="10" /></a>

**Related Papers**:
-  M. Zhao, T. Anzai, F. Shi, X. Chen, K. Okada and M. Inaba, "Design, Modeling, and Control of an Aerial Robot DRAGON: A Dual-Rotor-Embedded Multilink Robot With the Ability of Multi-Degree-of-Freedom Aerial Transformation," in IEEE Robotics and Automation Letters, vol. 3, no. 2, pp. 1176-1183, April 2018.
# how to use:

## 0. calibration: 
    Calibration is via rosserial between on-board processor and spinal. Please check the wiki.
## 1. robot bringup command:

   - **real machine**: ``` $ roslaunch dragon bringup.launch ```
         
     **note**: please check the servo angles before takeoff. use  `$ rostopic echo -c /servo/states` to check whether any angle exceeds the normal value (e.g. 5 -> 4095).

   - **simulation**: ``` $ roslaunch dragon bringup.launch real_machine:=false simulation:=true headless:=false ```

     **フラフープの3視点表示** `roslaunch dragon bringup.launch sim:=true headless:=false worldtype:=hula_hoop`
     - 左は DRAGON を追う斜め上からの視点。右上は最寄りの輪の正面、右下は側面。水平な輪の正面は真上から見る。
     - 各補助画面の左下に世界座標の正方向を表示する（赤 X、緑 Y、青 Z）。矢印は画面上の向き、⊙ は手前、⊗ は奥を示す。斜めの軸は矢印と記号を組み合わせて読む。
     - `multi_view` は `hula_hoop` のみ既定で `true`。`multi_view:=false` で通常の単一画面に戻る。`tps_mode:=true` を併用すると左画面が TPS カメラに従う。

     **Gazebo views** Run `roslaunch dragon bringup.launch sim:=true headless:=false worldtype:=hula_hoop`.
     - The left view follows DRAGON from above and behind. The upper right looks along the nearest hoop's axis (from above for a horizontal hoop). The lower right shows its side.
     - The lower left of each inset shows the positive world axes (red X, green Y, blue Z). Arrows show the direction on screen. A circled dot (⊙) points toward you and a circled cross (⊗) points away. Oblique axes show both an arrow and a depth symbol.
     - `multi_view` defaults to `true` only for `hula_hoop`. Set `multi_view:=false` for a single view. With `tps_mode:=true`, the TPS camera controls the left view.

     **third-person view**: add `tps_mode:=true` to load the `tps_view` plugin into gzclient. The Gazebo camera then follows `/dragon/tps_camera/pose`, which the `tps_camera` node of `aerial_robot_simulation` publishes (e.g. `roslaunch dracomancer pose.launch tps_mode:=true`, also from another machine). That node keeps the camera on DRAGON, orbits it with a joystick, and publishes TF frame `tps_camera`.

## 2. tele-operation
   **note**: after the robot completely transforms to normal form

   - **keyboard**: please check instruction [wiki](https://github.com/JSKAerialRobot/aerial_robot/wiki/keyboard_operation)
   - **joystick**: please check instruction [wiki](https://github.com/JSKAerialRobot/aerial_robot/wiki/joystick_operation)
   
## 3. transformation demostration
   **note**: after the robot completely hovering with the message `Hovering!`
   
   - defualt dragon pose: ``` $ rosrun dragon transformation_demo.py  _mode:=0```
   - spiral pose: ``` $ rosrun dragon transformation_demo.py  _mode:=1```
   - m-like pose: ``` $ rosrun dragon transformation_demo.py  _mode:=2```
   - normal pose: ``` $ rosrun dragon transformation_demo.py  _reset:=1```
   - reverse normal pose: ``` $ rosrun dragon transformation_demo.py  _reverse_reset:=1```
