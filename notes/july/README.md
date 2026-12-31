# 7 月 25 日的实验记录

把曲线拟合里的东西换成 C 来写，矩阵相乘、Cholesky 分解、求导、阻尼和位姿更新都得自己处理。这里保留了当时各个模块的测试清单、错误报告和移植笔记。原始记录只整理了文件名和行尾空白。

| 模块 | 当时遇到的问题 | 记录 | 后续代码 |
| --- | --- | --- | --- |
| 线性代数 | 特征值算对了，为什么特征向量还会错？ | [排错](linalg/bugs.txt) · [测试](linalg/tests.txt) · [移植](linalg/porting.txt) | [tiny_linalg](https://github.com/Hzidbdb/tiny_vio/tree/main/tiny_linalg) |
| LM 优化 | 明明给对角线加了阻尼，矩阵怎么又变成零了？ | [排错](opt/bugs.txt) · [测试](opt/tests.txt) · [移植](opt/porting.txt) | [tiny_opt](https://github.com/Hzidbdb/tiny_vio/tree/main/tiny_opt) |
| 扩展卡尔曼滤波 | 同一个数组同时用作输入和输出，为什么会收到编译警告？ | [排错](ekf/bugs.txt) · [测试](ekf/tests.txt) · [移植](ekf/porting.txt) | [tiny_ekf](https://github.com/Hzidbdb/tiny_vio/tree/main/tiny_ekf) |
| EPnP | 为什么有时投影是对的，点却都在相机后面？ | [排错](pnp/bugs.txt) · [测试](pnp/tests.txt) · [移植](pnp/porting.txt) | [tiny_pnp](https://github.com/Hzidbdb/tiny_vio/tree/main/tiny_pnp) |

## 顺着一次失败往回找

可以从 [LM 的第一个错误](opt/bugs.txt) 看起。第一次迭代里阻尼变得很大，最后解算失败。再往下追，问题出在矩阵分解函数的第一行。

```c
mat_cholesky(H_aug, H_aug, n);  // 清空输出时，输入也一起被清掉了
mat_cholesky(H_aug, L, n);      // 换成独立的输出数组
```

再读 [EKF 的记录](ekf/bugs.txt)，会碰到另一个输入、输出共用内存的问题。这次要看函数声明里的 `restrict`。两个例子都适合在看算法之前，先把数据在内存里怎么走画出来。

## 复现时注意版本

这些笔记里的路径、函数签名和统计数来自当时的代码。标了「待实机验证」的条目仍按原样保留，不能据此推断开发板上的性能。要编译完整 C 库，请使用 [tiny_vio 的构建说明](https://github.com/Hzidbdb/tiny_vio#readme)。要单独看共面棋盘格的处理，可以跑这里的 [Python EPnP 实验](../../ch07/pnp/)。
