# 第 6 讲 · 同一条曲线，三种写法

用 $y = \exp(ax^2 + bx + c)$ 生成 100 个点。生成数据时取 $(a,b,c)=(1,2,1)$，拟合时故意从 $(2,-1,5)$ 出发。先关掉噪声看计算对不对，再加回噪声看结果会偏多少。

![g2o 对 100 个加噪观测点的拟合，红点为观测值，蓝线为拟合结果](fit.png)

图由 `g2o_slam --plot fit.png` 生成。三份程序都从 [curve_data.hpp](curve_data.hpp) 读取同样的初值、采样规则和随机种子。原稿用 OpenCV 生成噪声，整理后换成 C++ 标准库，这样手写版和 Ceres 版都可以单独跑。

## 1. 手写高斯–牛顿

对照 [slam_newton.cpp](slam_newton.cpp) 看一次迭代。

1. 令 $f_i = \exp(ax_i^2+bx_i+c)$，取 $r_i = y_i-f_i$，总代价为 $\sum_i r_i^2$。
2. 把梯度写成列向量 $J_i = -f_i [x_i^2, x_i, 1]^T$。这里用的是观测值减预测值，三项都要带负号。
3. 累加 $H = \sum_i J_i J_i^T$ 和 $b_{\mathrm{rhs}} = -\sum_i J_i r_i$，用 Eigen 的 LDLT 分解求解 $H\Delta = b_{\mathrm{rhs}}$。
4. 先用新参数计算代价，再决定是否接受这一步。代价没有下降时，保留上一次的参数并停止。

## 2. Ceres 自动求导

在 [slam_ceres.cpp](slam_ceres.cpp) 的 `operator()` 里只写残差表达式。`AutoDiffCostFunction<CurveFittingCost, 1, 3>` 里的 1 是每个观测的残差维数，3 是同一组待估参数的维数。100 个残差块共享一个 `abc`。

## 3. g2o 图优化

在 [g2o_slam.cpp](g2o_slam.cpp) 里，三个参数放在一个顶点里，每个观测是一条一元边。`computeError()` 和 `linearizeOplus()` 分别对应前面推的残差和导数。原稿注释里有一份高斯–牛顿写法，后面又写了 LM。现在用 `--gn` 就可以切换。

## 从仓库根目录运行

手写版按[首页](../README.md)编译即可。下面两个选项可以分开使用，缺哪个库就先关掉对应选项。Ceres 版需要 Ceres 2.x，g2o 版需要导出 `g2o::core` 和 `g2o::solver_dense` 的 g2o，以及用于画图的 OpenCV。两者用 C++17 编译。

```bash
cmake -S . -B build-fit -DSLAM14_WITH_CERES=ON -DSLAM14_WITH_G2O=ON
cmake --build build-fit
./build-fit/slam_newton
./build-fit/slam_ceres
./build-fit/g2o_slam --plot build-fit/fit.png
./build-fit/g2o_slam --gn --no-noise
(cd build-fit && ctest --output-on-failure)
```

三个程序都可以加 `--no-noise`。比较各自**最后一行**的 `cost` 和 `abc` 即可。Ceres 迭代日志中的目标值带有 $1/2$ 系数，最后一行统一用残差平方和。

| 数据 | 手写版、Ceres 和 g2o 的参数结果（本次运行） | 残差平方和 |
| --- | --- | --- |
| 无噪声 | 1，2，1 | 接近 0 |
| 噪声标准差为 1 | 0.907011，2.1104，0.974165 | 84.1812 |

验证环境为 MinGW GCC 16.2、Eigen 3.4.0、Ceres 2.1.0、g2o `20241228_git` 和 OpenCV 4.12.0。不同标准库生成的正态分布样本可能不同。测试会检查无噪声时能否恢复参数、有噪声时拟合代价是否不高于用真值计算的代价。

## 环境笔记

最初在 Ubuntu 上用 VS Code 写这个练习。遇到 Eigen 头文件标红时，先检查 CMake 是否找到了 Eigen。安装在自定义目录时，可以向 CMake 传入 `-DCMAKE_PREFIX_PATH=/path/to/install`，也可以用 `-DEigen3_DIR=/path/to/cmake` 指向包含 `Eigen3Config.cmake` 的目录。编辑器可读取 CMake 导出的 `compile_commands.json`。

[4 月的带注释原稿](https://github.com/Hzidbdb/-slam14-/tree/e65223afa4624d10ed642587d49f918838f0936e/ch06) · [更早的 master 分支](https://github.com/Hzidbdb/-slam14-/tree/master/Newton_slam/build) · [后来手写 LM 遇到的问题](../notes/july/opt/bugs.txt)
