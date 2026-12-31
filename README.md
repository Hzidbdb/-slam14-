# 视觉 SLAM 十四讲 · 学习笔记

记录我在学习《视觉 SLAM 十四讲》时遇到的问题和一些体会。先从一个可以直接跑的例子开始。

## 高斯–牛顿法能从 100 个点里找回一条曲线吗？

用 $y = \exp(ax^2 + bx + c)$ 生成 100 个点。生成数据时取 $(a,b,c)=(1,2,1)$，拟合时故意从 $(2,-1,5)$ 出发。先关掉噪声看计算对不对，再加回噪声看结果会偏多少。

### 在 Ubuntu 上跑一遍

在仓库根目录打开终端。需要 C++11、CMake 3.14 或更新版本，以及 Eigen 3.3 或更新版本。

```bash
sudo apt update
sudo apt install build-essential cmake libeigen3-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/slam_newton --no-noise
./build/slam_newton
(cd build && ctest --output-on-failure)
```

看输出中每一行的 `cost` 和 `abc`。关闭噪声时，参数应该回到 `1 2 1`，残差平方和接近零。开启噪声时，观测点不再恰好落在曲线上，最后的 `cost` 通常大于零。

### 对照代码看一次迭代

1. [计算残差](Newton_slam/slam_newton.cpp)。令 $f_i = \exp(ax_i^2+bx_i+c)$，取 $r_i = y_i-f_i$，总代价为 $\sum_i r_i^2$。
2. 代码把梯度写成列向量 $J_i = -f_i [x_i^2, x_i, 1]^T$。容易漏掉这个负号，因为这里用的是观测值减预测值。
3. 累加 $H = \sum_i J_i J_i^T$ 和 $b_{\mathrm{rhs}} = -\sum_i J_i r_i$，用 Eigen 的 LDLT 分解求解 $H\Delta = b_{\mathrm{rhs}}$。
4. 先用新参数计算代价，再决定是否接受这一步。代价没有下降时，保留上一次的参数并停止。

原来用 OpenCV 生成噪声的版本保留在 [master 分支](https://github.com/Hzidbdb/-slam14-/tree/master/Newton_slam/build)。这里用 C++ 标准库生成噪声，把源码和构建目录分开了。想看带阻尼的做法，可以接着读 [tiny_vio 里的 LM 求解器](https://github.com/Hzidbdb/tiny_vio/tree/main/tiny_opt)。

<details>
<summary>第 15 讲 · 这里是不是来过？</summary>

![一辆小车依次经过六个项目，沿心形轨迹回到第一行笔记](notes/loop.svg)

**回环检测通过。**

从这条曲线出发，到 [Gazebo 里建图](https://github.com/Hzidbdb/slam)，再让小车[跑完四个点回到原点](https://github.com/Hzidbdb/finally-rmtest)。后来有了[真的小车](https://github.com/Hzidbdb/znc)、[写到天亮的导航库](https://github.com/Hzidbdb/tiny_vio)，还有[给自己做的编译按钮](https://github.com/Hzidbdb/KEIL-C251-FOR-VSCODE)。

7 月 27 日清晨，你在 `tiny_vio` 里写，通宵之后把想说的都忘了。那就把这一句留给你。

**小车已经学会自己回家了。写小车的人，今晚也记得早点睡。** 🌙

</details>
