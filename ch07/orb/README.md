# 第 7 讲 · 两张图里的 ORB 特征能对上吗？

原练习在两张图上分别找到了关键点，算第二组描述子时却又传了一次 `img1`。这行能跑完，画出来也有连线。要看出哪里不对，可以给两张图设一个已知的位移。

## 先跑合成图

在仓库根目录执行。需要 C++17、CMake 3.14 及以上版本和 OpenCV C++ 开发包（Ubuntu 可安装 `libopencv-dev`）。本练习可以单独构建，全程无需图形界面。

```bash
cmake -S ch07/orb -B build/orb
cmake --build build/orb
./build/orb/orb_match --demo build/orb/demo
(cd build/orb && ctest --output-on-failure)
```

[程序](orb_match.cpp) 把第一张图向右移 27 像素、向下移 13 像素。用第二张图里的点减去第一张图里的点，结果应接近 `(27, 13)`。最后一行统计位移误差小于 3 像素的匹配。至少 30 对满足要求且占筛选结果的一半以上，平移检查才通过。另一项测试用纯色图检查没有关键点时能否正常退出。

## 换成自己的照片

选两张场景有重叠的照片，把路径换成自己的。

```bash
./build/orb/orb_match first.jpg second.jpg build/orb/pair
```

最后一个参数是文件名前缀，省略时用当前目录的 `orb`。目录需已存在，同名图片会被覆盖。上例在 `build/orb/` 下生成三张图。

- `pair-keypoints.png` 标出第一张图的关键点。
- `pair-all.png` 画出按汉明距离做暴力匹配得到的全部连线。
- `pair-good.png` 只保留距离不超过 `max(2 × 最小距离, 30)` 的连线。这是练习里的经验阈值，重复纹理仍可能留下错配。
