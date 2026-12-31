# 从一张深度图到一片点云

学完针孔相机模型，可以把投影过程倒过来做一次。已知像素在图像里的位置，再给它一个深度，就能算出一个三维点。把这些点涂上原图的颜色，写进 PLY，转个角度就能看到哪些位置凸出来了。

这份练习从单张 RGB 图像估计深度的脚本整理而来。**单目相对深度只能用来观察形状**，没有可靠的米制尺度。模型给出的数值还可能带偏移，用它生成的点云不能直接量距离。

## 先试一个平面

在本目录运行，离线示例只需要 Python 3 和 NumPy ≥ 1.22。

```sh
python -c "import numpy as np; np.save('plane.npy', np.full((60, 80), 2.0))"
python depth_to_ply.py --depth plane.npy --output plane.ply
python -B -m unittest -v test_depth_to_ply
```

用 MeshLab 打开 `plane.ply`，应该能看到 4,800 个白点组成的平面，所有点的 Z 都等于 2。把原脚本里严格小于第 99 百分位的筛法改为包含边界，就是为了让这张等深图也能留下点。输出文件已存在时请换个名字。

也可以直接传内存里的数组，省去读写深度图的步骤。

```python
import numpy as np
from depth_to_ply import backproject, write_ply

depth = np.array([[2, 2], [2, 4]])
rgb = np.array([[[255, 0, 0], [0, 255, 0]],
                [[0, 0, 255], [255, 255, 255]]], dtype=np.uint8)
points, colors = backproject(depth, rgb, intrinsics=(2, 2, 1, 1))
write_ply("four.ply", points, colors)
```

## 坐标和深度怎么选

像素 `(u, v)` 从左上角的 `(0, 0)` 起算。沿用练习里显示点云的习惯，X 向右、Y 向上、Z 向前。相对于图像坐标，Y 翻转了一次。上面四个点里，左上角的红点应落在 `(-1, 1, 2)`。

```text
X =  (u - cx) * Z / fx
Y = -(v - cy) * Z / fy
```

| 参数 | 什么时候用 |
| --- | --- |
| `--kind depth` | 直接取 Z = d，适合数值越大越远的图。这是 `--depth` 的默认值 |
| `--kind inverse` | 取 Z = 1/d，适合数值越大越近的图。这是本地模型模式的默认假设。相对分数取倒数仍是伪深度 |
| `--intrinsics FX FY CX CY` | 传入与当前图像分辨率对应的像素内参。省略时取长边像素数作为焦距，光心近似为 `(宽/2, 高/2)`。脚本不做畸变校正 |
| `--percentile 100` | 保留全部有限正深度。默认保留到 Z 的第 99 百分位，过滤发生在取倒数之后 |
| `--max-points 200000` | 超过上限才降采样。使用固定随机种子，便于比较两次结果 |

## 加上颜色，或用本地模型

已有 `H×W` 的 `.npy` 数据时，安装了 OpenCV 的环境还可以用 `--image` 传入尺寸相同、像素对齐的彩色图。不要把调色后的预览图当成原始深度数组。

```sh
python depth_to_ply.py --depth depth.npy --image frame.png --output color.ply
```

如果已经在本地配置好 PyTorch、OpenCV 和可导入的 `depth_anything_v2`，也可以指定自己的相对深度模型权重。脚本不下载权重。编码器可选 `vits`、`vitb`、`vitl`，须与权重匹配。

```sh
python depth_to_ply.py --image frame.png --checkpoint depth_anything_v2_vitb.pth --encoder vitb --output estimate.ply
```
