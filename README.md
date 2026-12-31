# 视觉 SLAM 十四讲 · 学习笔记

从拟合一条曲线开始，到拿两张图做匹配，再到用棋盘格算位姿。这里放的是读书时动手写过的练习，以及后来把这些计算搬上智能车时留下的记录。

## 按问题找代码

| 练习 | 可以动手验证的问题 | 入口 |
| --- | --- | --- |
| 第 6 讲 · 非线性优化 | 同一组观测，手写高斯–牛顿、Ceres、g2o 会算出同一条曲线吗？ | [三种写法和拟合图](ch06/) |
| 第 7 讲 · 特征匹配 | 把图向右移 27 像素、向下移 13 像素，ORB 能找回多少对正确匹配？ | [ORB 与汉明距离](ch07/orb/) |
| 第 7 讲 · 位姿估计 | 棋盘格上的点都在同一平面，EPnP 该怎么选控制点？ | [NumPy 版 EPnP 与 LM](ch07/pnp/) |
| 扩展 · 点云 | 一张等深图为什么会被过滤得一个点都不剩？ | [深度反投影与 PLY](experiments/depth/) |
| 扩展 · 平面投影 | 斜着看 A4 纸，半径 6 cm 的圆在画面里是什么样？ | [OpenCV 与 MaixCAM](experiments/maixcam/) |
| 扩展 · 手写线代 | 一次展开四项的点积，遇到三维向量怎么办？ | [C99 向量和矩阵](experiments/linalg/) |

## 第一次跑

先试第 6 讲的手写版和 C 语言线代练习。下面的命令在 Ubuntu 仓库根目录执行，默认构建只需要 C/C++ 编译器、CMake 3.14 以上和 Eigen 3.3 以上。

```bash
sudo apt update
sudo apt install build-essential cmake libeigen3-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/slam_newton --no-noise
./build/slam_newton
(cd build && ctest --output-on-failure)
```

第一遍从 `(2, -1, 5)` 出发，应该能找回 `(1, 2, 1)`。第二遍加上噪声后，观察每一步的参数和残差平方和。

### 可选的 C++ 练习

下列选项可以单独打开。三个都打开时需要 C++17、Ceres 2.x、g2o 和 OpenCV 开发包。CMake 找不到自定义安装目录时，参看[第 6 讲的环境笔记](ch06/README.md#环境笔记)。

```bash
cmake -S . -B build-all -DCMAKE_BUILD_TYPE=Release \
    -DSLAM14_WITH_CERES=ON -DSLAM14_WITH_G2O=ON -DSLAM14_WITH_ORB=ON
cmake --build build-all
(cd build-all && ctest --output-on-failure)
```

要看拟合结果，打开 `build-all/fit.png`。要看匹配连线，打开 `build-all/ch07/orb/demo-good.png`。没有本地照片也能跑。

### Python 离线实验

在装有 NumPy 和 OpenCV 的 Python 3 环境执行。测试使用合成数据，无需下载模型或打开摄像头。

```bash
python -m pip install "numpy>=1.22" opencv-python
python -B -m unittest discover -s ch07/pnp -v
python -B -m unittest discover -s experiments/depth -v
python -B -m unittest discover -s experiments/maixcam -v
```

## 按当时的顺序翻一遍

- **4 月**　先写高斯–牛顿，再把同一个残差交给 Ceres 和 g2o。做 ORB 的时候，第二张图的关键点找对了，算描述子却又传了第一张图。后来的合成平移测试就用来抓这个错误。
- **6 月**　从深度图反投影到点云，又试了纸面投影。一个要给像素补上深度，另一个利用已知平面的四个角点。
- **7 月**　把矩阵运算、LM、EKF 和 PnP 拆成小模块。留下了 [12 份排错、测试和移植记录](notes/july/)。后来加入 IMU 预积分和滑动窗口的版本在 [tiny_vio](https://github.com/Hzidbdb/tiny_vio)。

还记得以前的文件名？可以从[文件对照表](notes/)找到原稿和整理版。也可以直接翻[学习原稿](https://github.com/Hzidbdb/-slam14-/tree/e65223afa4624d10ed642587d49f918838f0936e)。原稿保留了当时的错误和注释，部分 Python 脚本只摘录计算过程。运行时请用当前分支。

<details>
<summary>第 15 讲 · 这里是不是来过？</summary>

![一辆小车依次经过六个项目，沿心形轨迹回到第一行笔记](notes/loop.svg)

**回环检测通过。**

从这条曲线出发，到 [Gazebo 里建图](https://github.com/Hzidbdb/slam)，再让小车[跑完四个点回到原点](https://github.com/Hzidbdb/finally-rmtest)。后来有了[真的小车](https://github.com/Hzidbdb/znc)、[写到天亮的导航库](https://github.com/Hzidbdb/tiny_vio)，还有[给自己做的编译按钮](https://github.com/Hzidbdb/KEIL-C251-FOR-VSCODE)。

7 月 27 日清晨，你在 `tiny_vio` 里写，通宵之后把想说的都忘了。那就把这一句留给你。

**小车已经学会自己回家了。写小车的人，今晚也记得早点睡。** 🌙

</details>
