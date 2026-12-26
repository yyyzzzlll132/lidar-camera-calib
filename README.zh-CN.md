# 激光雷达-相机外参交互标定工具

[![Tests](https://github.com/yyyzzzlll132/lidar-camera-calib/actions/workflows/tests.yml/badge.svg)](https://github.com/yyyzzzlll132/lidar-camera-calib/actions/workflows/tests.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python 3.8+](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](https://www.python.org/)

一个小工具，用于**目视微调 3D 激光雷达与相机之间的外参**。把一帧雷达点云投影到相机图像上，
按深度着色（近红远蓝），用键盘实时调整 6 自由度外参（可选调畸变系数），
直到点云落在对应物体上，按 `Esc` 输出 `manual_T`。

![demo](docs/demo.jpg)

*合成演示帧（`examples/demo_frame`，不需要 ROS 或 bag）。彩色点是用
`examples/demo_calib.json` 投影的雷达点云，正好落在渲染的物体上。*

English documentation: [README.md](README.md)

## 功能

- **离线 / 在线**：读取 bag 抽出的 `image.jpg + cloud.npy`，或订阅 ROS 1 实时话题。
- **针孔 + 鱼眼**：`plumb_bob`（k1,k2,p1,p2,k3）和 `equidistant`（Kannala-Brandt k1..k4）。
- **交互微调**：平移/旋转，粗/细步长；可调畸变系数；`--fix-rotation` 可锁定理想水平安装。
- **抽帧工具**：`extract_frame.py` 从 rosbag 自动挑时间同步最好的一对图像+点云。
- **定量评估**：`eval_extrinsic_edge.py` 把雷达深度跳变点投影到图像 Canny 边缘，输出像素误差。
- **自带演示 + 单元测试**：不接硬件也能跑；离线交互模式不依赖 ROS。

## 环境要求

- Python 3.8+
- 离线模式：`numpy`、`opencv-python`（`pip install -r requirements.txt`）
- 在线模式 / `extract_frame.py` / `eval_extrinsic_edge.py`：ROS 1 Noetic 的
  Python 包（`rospy`、`rosbag`、`cv_bridge`、`sensor_msgs`）。请先
  `source /opt/ros/noetic/setup.bash`，并使用系统 Python `/usr/bin/python3`。
- 交互窗口需要显示器（Linux/X11 测试过）；无显示器可用 `--preview-out` 渲染一帧到文件。

## 安装

```bash
git clone https://github.com/yyyzzzlll132/lidar-camera-calib.git
cd lidar-camera-calib
pip install -r requirements.txt
```

## 快速开始：合成演示（不需要 ROS）

```bash
# 1. （可选）重新生成演示帧和 demo_calib.json
python3 examples/make_demo_frame.py

# 2. 启动交互工具
./run_calib_interactive.sh --frame examples/demo_frame \
    --calib-json examples/demo_calib.json

# 或直接运行
python3 interactive_calib.py --offline-dir examples/demo_frame \
    --calib-json examples/demo_calib.json

# 无界面预览（渲染一帧存成图片后退出）
python3 interactive_calib.py --offline-dir examples/demo_frame \
    --calib-json examples/demo_calib.json --preview-out preview.jpg
```

用键盘调整，点云会跟着离开物体；按 `R` 复位，按 `Esc` 打印最终的 `manual_T`。

## 真实数据流程

### 1. 准备 `calib.json`

```bash
cp calib.example.json calib.json
```

填入相机内参和初始外参（格式见下文）。`calib.json` 已加入 `.gitignore`，
自己的标定结果不要提交进仓库。

### 2. 从 bag 抽一帧（ROS 1）

```bash
source /opt/ros/noetic/setup.bash
/usr/bin/python3 extract_frame.py --bag your.bag \
    --image-topic /usb_cam0/image_raw \
    --cloud-topic /point_cloud_raw \
    --out frame
```

不填 `--time` 时自动选时间差最小的一对图像/点云；`--time 5.0` 选 bag 起点后第 5 秒附近的一对。

输出：`frame/image.jpg`、`frame/cloud.npy`（Nx3 float32，雷达系）、`frame/meta.json`。

### 3. 交互微调

```bash
./run_calib_interactive.sh --frame frame
# 或：python3 interactive_calib.py --offline-dir frame --calib-json calib.json
```

点云按深度着色，对齐到真实物体（锥桶、墙面、杆子等）后按 `Esc`。

### 4. 使用结果

工具会打印：

```
manual_T (lidar -> camera, paste into your launch/config):
  [tx, ty, tz, qx, qy, qz, qw]
```

约定：`p_cam = R * p_lidar + t`，四元数顺序 `(x, y, z, w)`。
可以粘进融合/着色节点，或用来做下面的定量评估。

### 在线模式（ROS 1）

```bash
# 终端 1
rosbag play --loop your.bag
# 终端 2
source /opt/ros/noetic/setup.bash
./run_calib_interactive.sh --online \
    --image-topic /usb_cam0/image_raw \
    --point-topic /point_cloud_raw \
    --calib-json calib.json \
    --manual-t "[tx,ty,tz,qx,qy,qz,qw]"
```

## 按键

| 按键 | 功能 |
|---|---|
| `A` / `D` | 相机 X 平移（粗 0.02 m / 细 0.005 m） |
| `Q` / `E` | 相机 Y 平移 |
| `W` / `S` | 相机 Z 平移 |
| `←` / `→` | 绕 Z 的 yaw（粗 0.5° / 细 0.1°） |
| `↑` / `↓` | 绕 Y 的 pitch |
| `Z` / `C` | 绕 X 的 roll |
| `P` | 切换投影点大小（0=单像素，1..4 更大） |
| `1`..`5` | 选择畸变系数（equidistant: k1..k4；plumb_bob: k1,k2,p1,p2,k3） |
| `[` / `]` | 调小 / 调大选中的畸变系数（粗 0.005 / 细 0.0005） |
| `0` | 畸变系数复位 |
| `+` / `-` / `=` | 切换粗 / 细步长 |
| `R` | 清零全部修正（平移、旋转、畸变） |
| `Esc` | 退出并打印 `manual_T`（`q` 是平移键，不是退出） |

方向键使用 OpenCV/X11 键码（Linux 测试过）。开启 `--fix-rotation` 时旋转锁定为
雷达系下的 `R_x(90°)`（理想水平前视安装），只能调平移。

## `calib.json` 格式

```json
{
  "camera": {
    "camera_model": "plumb_bob",
    "intrinsics": [fx, fy, cx, cy],
    "distortion_coeffs": [k1, k2, p1, p2, k3]
  },
  "meta": {
    "image_topic": "/usb_cam0/image_raw",
    "points_topic": "/point_cloud_raw"
  },
  "results": {
    "T_lidar_camera": [tx, ty, tz, qx, qy, qz, qw]
  }
}
```

- `camera_model`：`plumb_bob`（5 个畸变系数，OpenCV 约定）或
  `equidistant`（4 个系数 `[k1, k2, k3, k4]`，Kannala-Brandt 鱼眼）。
- `intrinsics`：`[fx, fy, cx, cy]`，像素单位，需与图像分辨率对应。
- `T_lidar_camera`：**雷达 → 相机**，`p_cam = R * p_lidar + t`，四元数 `(x, y, z, w)`。
- `meta` 可选，仅记录信息。
- `results` 布局兼容
  [koide3/direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration)
  的输出（其 `results.T_lidar_camera` 就是雷达→相机）。
- 如果你的标定工具给的是**反方向**（相机→雷达），先求逆再填进 `T_lidar_camera`：

```python
import numpy as np
from calib import pose_vector_to_matrix, matrix_to_pose_vector

vec_cam_to_lidar = [...]  # 你的工具给出的相机->雷达

T = np.linalg.inv(pose_vector_to_matrix(vec_cam_to_lidar))
print(matrix_to_pose_vector(T).round(6).tolist())  # 填入 T_lidar_camera
```

## 命令行参数

### `interactive_calib.py`

| 参数 | 默认 | 作用 |
|---|---|---|
| `--calib-json` | `./calib.json` | 内参 + 初始外参 |
| `--manual-t` | 来自 `calib.json` | 初始 `[tx,ty,tz,qx,qy,qz,qw]` |
| `--offline-dir` | — | 从该目录读 `image.jpg` + `cloud.npy` |
| `--image-topic` | `/usb_cam0/image_raw` | 在线图像话题 |
| `--point-topic` | `/point_cloud_raw` | 在线点云话题 |
| `--max-depth` | `20.0` | 深度着色归一化上限（m） |
| `--view-width` | `1280` | 显示宽度（px） |
| `--point-size` | `1` | 投影点大小（0=单像素） |
| `--dist-k` | 来自 `calib.json` | 初始畸变系数（逗号/空格分隔） |
| `--fix-rotation` | 关 | 锁定旋转为 `R_x(90°)`，只调平移 |
| `--preview-out` | — | 渲染一帧存为图片并退出（无 GUI） |

### `extract_frame.py`（ROS 1）

| 参数 | 默认 | 作用 |
|---|---|---|
| `--bag` | 必填 | 输入 rosbag |
| `--time` | 自动 | 目标时刻（秒）；不填 = 自动挑同步最好的一对 |
| `--out` | `<repo>/frame` | 输出目录 |
| `--image-topic` | `/usb_cam0/image_raw` | 图像话题 |
| `--cloud-topic` | `/point_cloud_raw` | 点云话题 |

### `eval_extrinsic_edge.py`（ROS 1）

| 参数 | 默认 | 作用 |
|---|---|---|
| `--bag` | 必填 | 输入 rosbag |
| `--calib-json` | `<repo>/calib.json` | 内参/畸变 |
| `--manual-t` | 来自 `calib.json` | 要评估的外参 |
| `--dist-k` | 来自 `calib.json` | 覆盖畸变系数 |
| `--max-frames` | `8` | 评估的雷达帧数 |
| `--max-dist-px` | `30` | 残差离群阈值（px） |
| `--min-height` | `0.30` | 只保留高于地面这么多米的点（假定 +z 朝上） |
| `--out-vis` | `eval_vis.jpg` | 可视化输出图 |

## 定量评估

`eval_extrinsic_edge.py` 不需要标定板即可估计误差：

1. 用雷达自身极坐标网格构建距离图，挑深度跳变点（物体轮廓）——选点不用外参，避免循环论证；
2. 剔除地面点；
3. 用外参+内参把边缘点投影到图像；
4. 用距离变换计算每个投影点到最近 Canny 边缘的距离；
5. 输出 mean / RMS / median / P95（像素）和近似角度误差（`px / f`）。

```bash
python3 eval_extrinsic_edge.py --bag your.bag \
    --image-topic /usb_cam2/image_raw --cloud-topic /point_cloud_raw \
    --calib-json calib.json \
    --manual-t "[tx,ty,tz,qx,qy,qz,qw]" \
    --out-vis eval_vis.jpg
```

可视化图中：绿色 = 图像 Canny 边缘，红色 = 投影点（<3 px），品红 = 偏差较大。

## 工作原理

- 当前外参 `T = T_correction @ T_base`；`T_base` 来自 `--manual-t` 或 `calib.json`，
  键盘只修改 `T_correction`（平移、按相机轴的旋转、可选畸变系数）。
- 点云先用 `T` 变到相机系（`p_cam = T * p_lidar`），保留 `z > 0` 的点，再用 `K`
  和所选畸变模型投影。
- 深度映射为红→蓝渐变；HUD 显示当前修正量和畸变系数。
- 按 `Esc` 时组合 `T`，转换成 `[tx, ty, tz, qx, qy, qz, qw]` 并打印。

## 常见问题

| 现象 | 处理 |
|---|---|
| `ModuleNotFoundError: cv2` | `pip install -r requirements.txt`，或换一个有 OpenCV 的 Python |
| `extract_frame.py --help` 报错 | 新版脚本的 ROS 导入是懒加载，`--help` 不需要 ROS；确认用的是本仓库脚本 |
| `ModuleNotFoundError: rosbag` / `cv_bridge` | `source /opt/ros/noetic/setup.bash`，并使用 `/usr/bin/python3` |
| conda 的 Python 导不了 ROS | `PYTHON=/usr/bin/python3 ./run_calib_interactive.sh ...` |
| `cv2.imshow` 失败 / 无显示器 | 用 `--preview-out out.jpg`，或检查 `DISPLAY` |
| 方向键不能旋转 | 使用的是 Linux/X11 键码（81–84）；可先用平移或 `--fix-rotation`，见**按键** |
| 看不到投影点 | 检查 `T_lidar_camera` 是否为雷达→相机、`z > 0`、内参与图像分辨率匹配、`camera_model` 与畸变系数个数匹配 |
| 越调越偏 / 方向反了 | 键盘修正在相机系；确认**`calib.json` 格式**里的方向约定 |
| 点太多时卡顿 | 用 `--point-size 0`（向量化的单像素绘制） |

## 目录结构

```
lidar-camera-calib/
├── interactive_calib.py        # 交互投影 + 键盘微调
├── extract_frame.py            # ROS 1：从 bag 抽图像+点云
├── eval_extrinsic_edge.py      # ROS 1：边缘对齐定量评估
├── run_calib_interactive.sh    # 离线/在线启动脚本
├── calib.example.json          # calib.json 模板
├── calib/
│   ├── calib_loader.py         # 变换工具 + calib.json 加载
│   └── projection.py           # plumb_bob / equidistant 投影
├── examples/
│   ├── make_demo_frame.py      # 生成合成演示帧 + demo_calib.json
│   ├── demo_frame/             # image.jpg, cloud.npy, meta.json
│   └── demo_calib.json
├── tests/
│   ├── test_calib.py           # 标定数学与合成演示测试
│   └── test_frame_pairing.py   # 图像/点云时间配对测试
├── docs/demo.jpg               # 合成演示截图
├── requirements.txt
├── LICENSE                     # MIT
└── .github/workflows/tests.yml # CI：Python 3.8 / 3.10 / 3.12 跑单元测试
```

## 许可证

MIT —— 见 [LICENSE](LICENSE)。

## 致谢

- `calib.json` 布局参考
  [koide3/direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration)。
- 基于 ROS 1 Noetic、OpenCV 和 NumPy。
