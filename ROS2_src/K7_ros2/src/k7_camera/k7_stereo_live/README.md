# K7 双目相机实时深度图与彩色点云

将 LRCP 2MV USB 双目相机接到 K7，在板上运行 [live_evidence.py](stereo_evidence/live_evidence.py)，即可在电脑浏览器里同时查看**左目画面、实时深度图和可旋转的彩色点云**。可以暂停画面，读取中央区域距离，并下载同一帧的图像、深度矩阵和点云。

**使用已有标定看效果，按第 1 节操作即可。** 无需 MATLAB、ROS 2 或重新拍摄棋盘。实时程序依赖 Linux V4L2 和实体相机，直接双击 `index.html` 无法取流。

| 想做什么 | 入口 |
| --- | --- |
| 查看实时画面、评估测距 | [第 1 节](#live) · [第 4 节](#check) |
| 在自己的 OpenCV 或 ROS 2 程序中使用参数 | [左右目 YAML 与接入说明](K7_stereo_20261218/README.md) |
| 查看深度和点云算法 | [运行代码](stereo_evidence/) · [第 3 节](#engine) |
| 换相机后重新标定 | [第 2 节](#calibrate) · [标定脚本](calibration/) |

<a id="live"></a>
## 1. 从 GitHub 下载后启动实时预览

### 1.1 在 K7 上准备目录和环境

将完整的 `k7_stereo_live` 目录放到 K7 用户主目录下，保留子目录结构。若已克隆整个仓库，将下方 `cd` 路径改成仓库内的实际位置。电脑端只需 SSH 客户端和浏览器。

```text
k7_stereo_live/
├── K7_stereo_20261218/     本次实测参数 left.yaml、right.yaml 和使用说明
├── stereo_evidence/        实时入口、运行配置和网页
│   ├── live_evidence.py
│   ├── final.yaml、evidence.yaml、temporal.yaml
│   └── runtime/            采集、校正、深度计算和网页服务
├── capture_calibration.py  可选的棋盘照片采集程序
└── calibration/            可选的离线标定工具
```

板端使用 Ubuntu、Python 3、NumPy、PyYAML 及带 `ximgproc` 的 OpenCV。先在 **K7 终端** 检查依赖和设备。

```bash
cd ~/k7_stereo_live
python3 -c "import cv2, numpy, yaml; print('OpenCV', cv2.__version__); print('WLS', all(hasattr(getattr(cv2, 'ximgproc', None), n) for n in ('createRightMatcher', 'createDisparityWLSFilter')))"
v4l2-ctl --list-devices
```

应看到 `WLS True`。若 Ubuntu 系统 Python 缺少依赖或找不到 `v4l2-ctl`，可安装以下软件包后重查。若仍为 `WLS False`，检查 `python3 -c "import cv2; print(cv2.__file__)"`，确认当前 Python 加载的是带扩展模块的 OpenCV。

```bash
sudo apt update
sudo apt install python3-opencv python3-numpy python3-yaml v4l-utils
```

在设备列表中找到相机，检查支持 **MJPG 3840×1080** 的视频节点。以下用 `/dev/video73` 举例，重插后编号可能改变。若实际是 `/dev/video5`，检查命令用 `/dev/video5`，启动参数用 `--dev 5`。

```bash
v4l2-ctl -d /dev/video73 --list-formats-ext
```

### 1.2 首次运行时准备左右目参数

程序从 `stereo_evidence/` 读取两份 YAML。项目的 Git 忽略规则会排除这两份运行文件，下载后可用 [K7_stereo_20261218](K7_stereo_20261218/) 中的同版副本补齐。在 **K7 的 k7_stereo_live 目录**执行以下命令。已存在的参数不会被覆盖。

```bash
if [ ! -e stereo_evidence/left.yaml ] && [ ! -e stereo_evidence/right.yaml ]; then
    cp K7_stereo_20261218/left.yaml K7_stereo_20261218/right.yaml stereo_evidence/
fi
cmp K7_stereo_20261218/left.yaml stereo_evidence/left.yaml &&
cmp K7_stereo_20261218/right.yaml stereo_evidence/right.yaml &&
echo "Calibration OK"
```

看到 `Calibration OK` 表示两个运行文件都与本次标定副本一致。若提示文件缺失或内容不同，先核对相机和两份文件的来源，保留原有配置，避免混用不同批次。

**这台相机的物理左目对应拼接图右半幅。** 程序会自动拆分原始画面，单目为 1920×1080。遮住物理左镜头时，网页左目应变暗。更换设备、重新调焦或改变镜头相对位置后，请重新验证标定和右目纵向补偿。

### 1.3 启动并在电脑上查看

**在 K7 终端**启动服务。先关闭占用同一相机的采集或 ROS 节点。

```bash
cd stereo_evidence
python3 -B -u live_evidence.py --dev 73
```

看到 `Ready` 后保留终端。**在电脑本地另开一个 PowerShell 或终端**，把 `K7_IP` 替换为板端地址，按实际情况修改用户名 `kickpi`。登录后保持连接。

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:18906:127.0.0.1:18905 kickpi@K7_IP
```

用电脑浏览器打开 **[实时三画面](http://127.0.0.1:18906/align)**。服务只监听 K7 本机的 18905 端口，SSH 将它转发到电脑的 18906 端口。若浏览器直接运行在 K7 上，可打开 [板端本地页面](http://127.0.0.1:18905/align)，省去转发。

下次使用时，若路径、参数和设备号都没变，可直接在**电脑本地终端**用下面一条命令同时启动程序和转发。与上面的分步启动方式二选一。

```bash
ssh -t -o ExitOnForwardFailure=yes -L 127.0.0.1:18906:127.0.0.1:18905 kickpi@K7_IP "cd ~/k7_stereo_live/stereo_evidence && python3 -B -u live_evidence.py --dev 73"
```

### 1.4 看图、测距和保存

1. **左目画面**默认显示物理左目原图。点击“切换校正图”后再与深度图比较位置。
2. **实时深度**中暖色近、冷色远，黑色表示没有可靠深度。把有纹理的平板放在中央白框内，框内有效覆盖率达到 70% 后才显示距离中位数。
3. **三维点云**支持拖动旋转、滚轮缩放、右键平移和双击复位。点云预览可切换省流、均衡、精细三档，导出时保留全部有效点。
4. **同帧导出**先点“暂停画面”，再从“保存数据”分别下载左目原图 PNG、彩色深度图 PNG、深度矩阵 NPY 和点云 PLY。做数值分析时使用 NPY，单位为米，无效值为 NaN。

结束时，在运行程序的终端按 Ctrl+C 释放相机，单独建立的 SSH 转发也可按 Ctrl+C 关闭。仅关闭网页会让程序继续运行。

### 1.5 常见问题

| 现象 | 检查方法 |
| --- | --- |
| 无法打开相机 | 重新查设备编号、MJPG 模式和访问权限。用 `fuser -v /dev/video73` 检查占用，按实际设备号修改。 |
| 网页打不开 | 确认板端打印了 `Ready`，SSH 转发仍在线。若电脑端 18906 被占用，同步修改转发命令的本地端口和浏览器地址。 |
| 有原图但深度全黑 | 查看 [运行状态](http://127.0.0.1:18906/health.json) 中的 `status` 和 `published_valid_pixels`。先用明亮、有纹理的场景测试，再检查左右顺序、镜头遮挡及标定。 |
| 有深度但没有中央距离 | 检查白框覆盖率，避开玻璃、反光和大面积纯色区域。 |

<a id="calibrate"></a>
## 2. 从棋盘照片到标定参数

### 2.1 在 K7 采集

仅在需要重新标定时执行本节。先停止实时程序，两者使用同一台相机。在本地 PowerShell 执行下面的命令，替换板端地址和设备编号。

```powershell
ssh -t -o ExitOnForwardFailure=yes -L 127.0.0.1:18888:127.0.0.1:8888 kickpi@K7_IP "cd ~/k7_stereo_live && python3 -B -u capture_calibration.py --dev 73 --bind 127.0.0.1 --port 8888 --left-half right"
```

打开 [双目采集预览](http://127.0.0.1:18888/)，回到终端按回车保存一对，输入 q 再回车结束。[采集程序](capture_calibration.py) 每次在 `data/capture_时间戳/` 新建 `left/` 和 `right/`，按相同编号配对。

这台 LRCP 相机输出 MJPG 3840×1080，**原图右半幅对应物理左目**，存入 left 并作为 MATLAB Camera 1。原图左半幅存入 right。已拆分照片无需再次对调。重新安装或调焦后先遮挡单个镜头核对方向，并重验标定。

### 2.2 在电脑标定与复核

本次使用 A4 棋盘，10×7 个方格，9×6 个内角点，实测格长 25.00 mm。训练 88 对、独立留出 18 对。脚本要求至少 50 对训练和 15 对留出图，训练与留出各有 left/right 子目录。不同采集批次应使用不冲突的编号，支持 `第03组001照片.png` 这样的分组名。照片应覆盖中心、四角、远近与倾斜姿态。

| 步骤 | 代码 | 工作内容 |
| --- | --- | --- |
| 配对与初筛 | [calibrate_stereo.py](calibration/calibrate_stereo.py) | 核对编号、棋盘角点、文件摘要与图像质量 |
| 准备、调用、导出 | [calibration.py](calibration/calibration.py) | 分离训练与留出集，生成求解请求，导出 OpenCV 参数 |
| 双目求解 | [fit_matlab.m](calibration/fit_matlab.m) | MATLAB R2023b + Computer Vision Toolbox。两项径向畸变，估计切向畸变，固定 skew 为 0 |
| 独立验证 | [evaluate_holdout.py](calibration/evaluate_holdout.py) | 复核留出图的视差方向、行对齐误差与图像重叠情况 |

原始照片未随本目录发布。下列 PowerShell 示例从电脑上的 `k7_stereo_live` 目录运行，先把两组照片复制到电脑，再替换输入路径、实测格长和 MATLAB 路径。一次完整标定使用一个全新的输出目录。Python 需安装 OpenCV、NumPy 和 PyYAML。

```powershell
$py = 'python'
$train = '..\logs\capture_20261217_214704'
$hold = '..\logs\holdout_20261217_232701'
$out = '..\logs\stereo_fit_' + (Get-Date -Format 'yyyyMMdd_HHmmss')
& $py -B .\calibration\calibration.py prepare --train $train --holdout $hold --output $out --size 1920 1080 --pattern 9 6 --square-mm 25 --left-dir-is physical_left --radial 2
& $py -B .\calibration\calibration.py fit --output $out --matlab 'C:\Program Files\MATLAB\R2023b\bin\matlab.exe'
& $py -B .\calibration\calibration.py export --output $out --baseline-mm 15 30
& $py -B .\calibration\evaluate_holdout.py --calibration $out --training-dataset $train --holdout-dataset $hold --output "$out\holdout.json"
```

逐条检查命令是否成功。`--baseline-mm 15 30` 是基线筛查区间。求解产生的 MAT、NPZ、JSON 和报告留在输出目录。此次原始结果位于电脑的 `logs/stereo_20261217_fit01/`，保留了 `stereo_calibration.mat`、`stereo_params.npz` 与 `holdout.json`。若更换标定，验证通过后再将同批 left.yaml 与 right.yaml 成对更新至两端 stereo_evidence 目录，重新核验右目垂直补偿。

### 2.3 本机标定值

| 项目 | 左目 | 右目 |
| --- | ---: | ---: |
| 单目原始尺寸 | 1920×1080 | 1920×1080 |
| fx / fy，px | 966.8074 / 966.8206 | 963.7502 / 963.9162 |
| cx / cy，px | 999.8114 / 537.1494 | 984.4598 / 572.5557 |

双目基线 19.9006 mm，MATLAB 平均重投影误差 0.2534 px，独立留出 18 对行对齐通过，最差单对垂直误差 P95 为 0.441 px。随附的 [left.yaml](K7_stereo_20261218/left.yaml) 和 [right.yaml](K7_stereo_20261218/right.yaml) 包含全精度内参、畸变、校正旋转和投影矩阵。表内数值仅供查阅。

<a id="engine"></a>
## 3. 从双目画面到深度和点云

第 1.2 节核对参数后，`stereo_evidence/` 可独立运行。板端实测环境为 Ubuntu、Python 3.12.3、OpenCV 4.6.0（含 ximgproc）、NumPy 1.26.4 和 PyYAML 6.0.1。生成对照图另需 Pillow 和文泉驿正黑字体。

| 顺序 | 主要代码 | 输入与输出 |
| --- | --- | --- |
| 1 | [live_evidence.py](stereo_evidence/live_evidence.py)、[viewer_core.py](stereo_evidence/runtime/viewer_core.py) | 唯一实时入口和采集发布循环，一个相机进程同时供三个视图使用 |
| 2 | [capture_calibration.py](stereo_evidence/runtime/capture_calibration.py)、[live_capture.py](stereo_evidence/runtime/live_capture.py) | V4L2 单缓冲、自动曝光、读取最新帧并按物理左右拆分。这里的同名文件是内部模块 |
| 3 | [near.py](stereo_evidence/runtime/near.py)、[live_detail.py](stereo_evidence/runtime/live_detail.py) | 加载相机模型、校正、检测行对齐和视差方向，细化局部视差 |
| 4 | [depth_engine.py](stereo_evidence/runtime/depth_engine.py) | 双向 SGBM 匹配、WLS 滤波、左右一致性与纹理筛选、米制深度和 XYZ |
| 5 | [evidence.py](stereo_evidence/evidence.py) | 调整两侧匹配惩罚，用当前帧左右图、邻域和上帧证据复核部分候选点 |
| 6 | [temporal.py](stereo_evidence/temporal.py) | 对连续有效且稳定的像素做最多 10 帧滚动平均，按校正投影重新计算 XYZ |
| 7 | [viewer_http.py](stereo_evidence/runtime/viewer_http.py)、[realtime_depth.py](stereo_evidence/runtime/realtime_depth.py) | 发送同帧图像、深度和颜色，导出全量 PLY |
| 8 | [index.html](stereo_evidence/index.html)、[view.js](stereo_evidence/view.js)、[view.css](stereo_evidence/view.css) | 浏览器渲染点云、旋转缩放、锁帧和保存 |

**距离怎么算？** 校正后同一物体在左右图中的横坐标差为视差 d。校正投影主点相同的情况下，Z = f × B / d。使用匹配分辨率下的校正焦距约 300.30 px、基线约 0.0199006 m，故 Z 约为 5.9761 / d 米。不能把原始 1920 宽图的焦距直接代入 560 宽的视差。左目光心为原点，X 向右、Y 向下、Z 向前，X = (u − cx) × Z / fx，Y = (v − cy) × Z / fy。点的颜色取自同帧校正左图。

### 3.1 [final.yaml](stereo_evidence/final.yaml) 与匹配代码

| 参数 | 当前值 | 用途 |
| --- | --- | --- |
| 设备、模式 | /dev/video73，MJPG，3840×1080，申请 30 FPS | 30 FPS 为相机请求值。深度实际帧率看网页 |
| scale、线程 | 0.2916667、4 线程 | 每眼缩放到 560×315 |
| near_m / far_m | 0.135 / 4.0 m | 可发布范围，不能据此认定 13.5 cm 或 15 cm 已通过实测 |
| SGBM | 3WAY，48 档视差，最小视差 −1，5×5 块 | 根据标定和距离范围生成视差搜索区间 |
| 正常筛选 | 左右误差 ≤ 1 px、置信度 ≥ 128 | WLS λ = 8000，σColor = 1.5，滤波前后视差差值 ≤ 1 px |
| 纹理 | 21×21 邻域，灰度极差 ≥ 9 | 局部对比度过低时不发布 |
| right_trim_px | 在 960×540 下为 +2.45 px | 折合匹配图约 +1.43 px，仅用于这台相机当前安装状态 |

每秒左右检查一次几何关系。垂直中位偏差绝对值或垂直离散度超过 0.60 px、有效特征太少或分布不足时可能拒绝整帧。若频繁出现 `trim_unconfirmed`、`vertical_mismatch`，检查镜头遮挡、支架、曝光、左右顺序和标定，不用旧帧掩盖失败。

### 3.2 [evidence.yaml](stereo_evidence/evidence.yaml) 与新增点

- 两侧 SGBM 的 P1、P2 系数乘 1.35，从 200、800 变为 270、1080，减少暗部及低纹理表面的零碎视差跳变。
- 只有原始左右一致性通过且当前置信度在 [40, 128) 内的候选点参与复核。上帧若也只是候选，当前置信度还要达到 72。
- 5×5 内至少 3 个可靠邻点，3×3 视差极差 ≤ 0.875 px，原始与 WLS 视差差值 ≤ 0.625 px，保留原纹理门槛。
- 两次有效观测间隔 ≤ 0.24 s，灰度差 ≤ 9，视差差 ≤ 0.375 px。1 m 内还要求相对视差变化 ≤ 2.5%，更远时 ≤ 6%。通过后用当前帧视差重建三维坐标。

### 3.3 [temporal.yaml](stereo_evidence/temporal.yaml) 与防抖

窗口上限 10 帧，每个像素按连续有效观测单独计数。近处变化阈值由 2 mm 底值、2.5% 距离比例和 30 mm 上限共同控制，超过 1 m 后按距离增大，最远上限 180 mm。单点灰度变化超过 12、邻域变化过大、持续单向运动或间隔超过 0.24 s 都会打断历史。当前帧无效就保持无效。缓慢运动可能仍有平滑滞后。

<a id="check"></a>
## 4. 如何判断效果

### 现场评估

1. 固定相机，将有纹理的平板正对镜头，覆盖中央白框。从同一量距起点分别放到 50、60、80 cm，最后单独测试 15 cm 近距离。记录量距起点与左目光心的偏移。
2. 每个位置等画面稳定后连续观察数秒，记录中央距离中位数、波动范围和覆盖率。将读数与从左目光心量起的距离比较，统一换算为厘米。若覆盖不足，记录为无有效读数。
3. 缓慢靠近、移开平板，查看读数是否随之变化、边缘是否拖影。遇到反光、重复栅格或遮挡时，结合 `/health.json` 的 `status` 和 `published_valid_pixels` 判断是整帧失效还是局部缺点。

### 历史台架数据

- 一次 30 秒板端测试中，238 个样本均包含有效深度，平均输出 7.94 FPS，取帧至编码约 220.5 ms，整板 CPU 占用约 49.8%。该延迟不含网络、浏览器解码和显示时间。
- 一次同帧实拍对照中，两套算法使用相同原图，预热 10 帧后比较 16 帧。平均有效点从 109,911 增至 117,232，增加约 6.66%。这组数据仅衡量该场景的覆盖率，已知距离精度和实车避障仍需单独验证。

## 5. 同步与保留范围

使用 Git 分发时请保留 `K7_stereo_20261218/`、`stereo_evidence/` 及其 `runtime/` 子目录。第 4 节的历史测试数据、原始照片和 MATLAB 工程保存在本地，运行预览无需这些文件。日常启动无需 `--audit`，该选项会额外生成或覆盖对照图及统计文件。
