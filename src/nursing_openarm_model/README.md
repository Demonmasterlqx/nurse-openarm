# NursingRM 整车模型 v9.0

整车入口为 `urdf/nursing_openarm.urdf`。包内含 v9.0 底盘、四个全向轮、立架、层板、NUC、热相机组件，以及两套 OpenArm v1 七轴机械臂和左右镜像的固定手。URDF 已展开，全部网格均由本包提供。

![URDF 全关节零位，双臂自然下垂](preview_zero.png)

[运动检查姿态](preview.png) 中，左右肘关节各为 1.1 rad，左前轮转角为 0.45 rad。

## ROS 2 预览

将整个 `nursing_openarm_model` 目录放入 ROS 2 工作空间的 `src/`。以 ROS 2 Jazzy 为例，在工作空间根目录运行：

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/nursing_openarm_model --ignore-src -r -y
colcon build --packages-select nursing_openarm_model
source install/setup.bash
ros2 launch nursing_openarm_model display.launch.py
```

RViz 默认使用 `base_footprint`。关节面板可调节四个车轮和双臂各七个关节。固定手随腕部运动。无图形界面时，可用 `ros2 launch nursing_openarm_model display.launch.py gui:=false rviz:=false` 发布模型和零位关节状态。

浏览器预览时，在 [Robot Viewer](https://viewer.robotsfan.com/) 点击 **Load Folder**，选择含 `package.xml` 的整个 `nursing_openarm_model` 文件夹；如出现模型选择，打开 `urdf/nursing_openarm.urdf`。

## 坐标、活动部件和几何

- 单位为米、千克、弧度。`base_footprint` 在四个轮心平均位置的地面投影处。车架立柱定义 Z 向上，热相机侧为 X 向前，Y 向左。总装的整体偏移及倾斜已消除，各零件保持原装配位置。
- 四个 `*_wheel_joint` 为连续旋转关节，轴线通过两侧轮板中心。电机减速箱固定在底盘，轮毂与辊子绕主轮轴一起转动。减震器和被动辊子按 CAD 装配姿态固定。此模型面向描述、预览和运动学，不含底盘驱动或接触动力学控制器。
- 肩部 `openarm_left_link0_mount_joint` 和 `openarm_right_link0_mount_joint` 固定在 `rack_link`，根据 v9.0 首轴电机中心和 v1 的 62.5 mm 首轴偏距定位。两侧 `link0` 原点距车身中线约 133 mm，离地约 964 mm。七个臂关节的名称、轴向和限位沿用 v1 默认双臂配置。
- 车体可视网格取自 SolidWorks 总装的可见实体。`零件8` 只有参考几何。车体碰撞网格按零件凸包合并，车轮碰撞体为覆盖两排辊子的圆柱。双臂可视网格由 v1 原始 DAE 按材质转成米制 STL，并轻量化处理。左右镜像已写入顶点与三角面绕序；碰撞网格也已换算为米。
- 车体惯量按 CAD 质量属性合并。单个轮盘文件的整件质量为 0.826 kg；转动部件按零件实体的名义密度分配约 0.274 kg，其余质量和惯量归入固定电机部分。该分配未经实物称重标定。

## 固定手与腕部

- `openarm_{left,right}_hand` 的原点位于 `link7` 的 CNC 法兰座面中心 `(0, 0, 0.0495)` m。法兰座面直径 57 mm，四个 Ø3.2 mm 孔的方形孔距为 26.87 mm。手底面位于手坐标系 `z=0`，四个 Ø4.8 mm 孔的方形孔距为 26.56 mm。两组孔中心对齐后，每个孔的中心相差约 0.22 mm。
- 双臂零位下，两侧 `link7` 都是 +X 向车前、+Y 向车右、+Z 向下。STEP 实体 1 的拇指在 +X 侧，指尖向 −Y 的掌侧弯曲，安装在右腕。实体 2 的拇指在 −X 侧，安装在左腕，导出时绕 Z 转 180°。这样双拇指朝前，两掌相对。手与 TCP 的坐标轴均平行于 `link7`。要改变实物安装角，只改对应 `hand_joint` 的 `origin rpy` 即可。
- `openarm_{left,right}_hand_tcp` 取手网格沿远端 +Z 的最高指尖。相对 `hand` 的位置为左 `(6.675, 21.013, 85.923)` mm、右 `(6.675, −21.013, 85.923)` mm。手指固定；真实与模拟控制接口均为每侧七轴，真实硬件配置 `hand=false`，无 8 号电机。
- 碰撞网格保留掌心、拇指与其余手指之间的凹隙。腕部侧壁与法兰各用一个凸包。腕部惯量按保留的两件 CNC 铝件（2700 kg/m³）和九颗钢紧固件（7850 kg/m³）的闭合网格估算，每侧 0.10135 kg。固定手按均质实心聚合物（假设 1200 kg/m³）与各自 CAD 体积、质心和中心惯量估算，左 0.13743 kg、右 0.13741 kg；尚无实物称重。

## 资源来源

车体来自 `nursingRM_整车总装v9.0/整车总装.SLDASM`。双臂来自 `openarm_description` 的 `openarm_v1.0` 和 `v1/default_bimanual`，随包复制的网格放在 `meshes/arms/`。OpenArm 资源版权归 Enactic, Inc.，许可见 `LICENSE.OpenArm`。原始整车 CAD 未附再分发许可声明。

固定手来自提供的双实体 `robot-hands.step`，SHA-256 为 `39e9495610a6e3546a7bff7aad7e95673c3d9f9ee00dfe88b0ea2d4b0c82c791`。每件以底面四孔轴线的均值为原点，保留 STEP 的 +Z，Open CASCADE 三角化后换算为米，分别保存为 `meshes/arms/visual/fixed_hand_{left,right}.stl`。每手可视网格 7626 个三角形，碰撞网格经保体积二次误差简化为 1676 个三角形。固定手源文件未附许可声明。
