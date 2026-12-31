# 按原文件名找练习

以前有几份源码和 CMake 生成的文件放在同一个 `build/` 里。现在可以从下面的原稿进入当时的代码，再点右边看整理后的实验。

| 以前的文件或目录 | 当时在练什么 | 现在从哪里开始 |
| --- | --- | --- |
| [slam_newton.cpp](https://github.com/Hzidbdb/-slam14-/blob/e65223afa4624d10ed642587d49f918838f0936e/ch06/slam_newton.cpp) | 手推雅可比，解正规方程 | [高斯–牛顿](../ch06/slam_newton.cpp) |
| [slam_ceres.cpp](https://github.com/Hzidbdb/-slam14-/blob/e65223afa4624d10ed642587d49f918838f0936e/ch06/slam_ceres.cpp) | 给同一组参数添加 100 个残差块 | [Ceres 自动求导](../ch06/slam_ceres.cpp) |
| [g2o_slam.cpp](https://github.com/Hzidbdb/-slam14-/blob/e65223afa4624d10ed642587d49f918838f0936e/ch06/g2o_slam.cpp) | 对比高斯–牛顿和 LM，画出拟合曲线 | [g2o 源码](../ch06/g2o_slam.cpp) · [拟合结果](../ch06/fit.png) |
| [orb_slam.cpp](https://github.com/Hzidbdb/-slam14-/blob/e65223afa4624d10ed642587d49f918838f0936e/ch07/orb/orb_match.cpp) | 分别提取两张图片的描述子 | [两帧匹配](../ch07/orb/) |
| [live_pnp_py.py](https://github.com/Hzidbdb/-slam14-/blob/e65223afa4624d10ed642587d49f918838f0936e/ch07/pnp/epnp.py) | 从摄像头程序中单独取出位姿求解部分 | [棋盘格和 EPnP](../ch07/pnp/) |
| [depth_to_ply.py](https://github.com/Hzidbdb/-slam14-/blob/e65223afa4624d10ed642587d49f918838f0936e/experiments/depth/depth_to_ply.py) | 从深度值恢复三维点 | [点云导出](../experiments/depth/) |
| [maxicam.py 和 E.py](https://github.com/Hzidbdb/-slam14-/tree/e65223afa4624d10ed642587d49f918838f0936e/experiments/maixcam) | 提取轮廓，向 A4 纸面投影 | [平面上的圆](../experiments/maixcam/) |
| [ceres-egin/src](https://github.com/Hzidbdb/-slam14-/tree/e65223afa4624d10ed642587d49f918838f0936e/experiments/linalg/src) | 用 C 写点积、矩阵乘法和消元 | [手写线性代数](../experiments/linalg/) |

## 两条延伸路线

- **Gazebo 建图**　`考核/demo1/src` 的 61 个文件与 [slam 当时的源码](https://github.com/Hzidbdb/slam/tree/eb61c0d9b46b0cff17a37ee3de276c2f9f25a239/src) 逐一相同。想在 ROS 1 里启动小车、保存地图和做定位，跟着[更新后的启动说明](https://github.com/Hzidbdb/slam#readme)走。
- **MaixCAM 导航**　`tiny_linalg`、`tiny_opt`、`tiny_ekf` 和 `tiny_pnp` 的[测试、移植和排错笔记](july/)保留在这里。后来的 [tiny_vio](https://github.com/Hzidbdb/tiny_vio) 还加了 IMU 预积分和滑动窗口。比较两个版本时，先核对头文件里允许的点数和残差维度。
