# NursingRM 整车模型 v9.0

整车入口为 `urdf/nursing_openarm.urdf`。包内含 v9.0 底盘、四个全向轮、立架、层板、NUC、热相机组件，以及两套 OpenArm v1 七轴机械臂和平行夹爪。URDF 已展开，全部网格均由本包提供。

![URDF 全关节零位，双臂自然下垂](preview_zero.png)

[运动检查姿态](preview.png) 中，左右肘关节各为 1.1 rad，左夹爪主动指位移为 25 mm，左前轮转角为 0.45 rad。

## ROS 2 预览

将整个 `nursing_openarm_model` 目录放入 ROS 2 工作空间的 `src/`。以 ROS 2 Jazzy 为例，在工作空间根目录运行：

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/nursing_openarm_model --ignore-src -r -y
colcon build --packages-select nursing_openarm_model
source install/setup.bash
ros2 launch nursing_openarm_model display.launch.py
```

RViz 默认使用 `base_footprint`。关节面板可控制四轮、双臂和每只夹爪的主动指，另一指跟随。无图形界面时，可用 `ros2 launch nursing_openarm_model display.launch.py gui:=false rviz:=false` 发布模型和零位关节状态。

浏览器预览时，在 [Robot Viewer](https://viewer.robotsfan.com/) 点击 **Load Folder**，选择含 `package.xml` 的整个 `nursing_openarm_model` 文件夹；如出现模型选择，打开 `urdf/nursing_openarm.urdf`。

## 坐标、活动部件和几何

- 单位为米、千克、弧度。`base_footprint` 在四个轮心平均位置的地面投影处。车架立柱定义 Z 向上，热相机侧为 X 向前，Y 向左。总装的整体偏移及倾斜已消除，各零件保持原装配位置。
- 四个 `*_wheel_joint` 为连续旋转关节，轴线通过两侧轮板中心。电机减速箱固定在底盘，轮毂与辊子绕主轮轴一起转动。减震器和被动辊子按 CAD 装配姿态固定。此模型面向描述、预览和运动学，不含底盘驱动或接触动力学控制器。
- 肩部 `openarm_left_link0_mount_joint` 和 `openarm_right_link0_mount_joint` 固定在 `rack_link`，根据 v9.0 首轴电机中心和 v1 的 62.5 mm 首轴偏距定位。两侧 `link0` 原点距车身中线约 133 mm，离地约 964 mm。关节名称、轴向、限位、手指联动和 TCP 均沿用 v1 默认双臂配置。
- 车体可视网格取自 SolidWorks 总装的可见实体。`零件8` 只有参考几何。车体碰撞网格按零件凸包合并，车轮碰撞体为覆盖两排辊子的圆柱。双臂可视网格由 v1 原始 DAE 按材质转成米制 STL，并轻量化处理。左右镜像已写入顶点与三角面绕序；碰撞网格也已换算为米。
- 车体惯量按 CAD 质量属性合并。单个轮盘文件的整件质量为 0.826 kg；转动部件按零件实体的名义密度分配约 0.274 kg，其余质量和惯量归入固定电机部分。该分配未经实物称重标定。

## 资源来源

车体来自 `nursingRM_整车总装v9.0/整车总装.SLDASM`。双臂来自 `openarm_description` 的 `openarm_v1.0` 和 `v1/default_bimanual`，随包复制的网格放在 `meshes/arms/`。OpenArm 资源版权归 Enactic, Inc.，许可见 `LICENSE.OpenArm`。原始整车 CAD 未附再分发许可声明。
