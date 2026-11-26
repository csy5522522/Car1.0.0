# YOLO 轮廓分割：部署、使用与专用物料训练

更新日期：2026-11-17。

本项目默认使用 YOLO11n-seg。实例掩膜产生目标边界；HSV/Lab 仅判断掩膜内颜色。圆环几何拟合、二维码解码和相机标定继续由原有模块负责。

## 当前能力边界

- 支持本地 `.pt`、`.onnx` 分割权重和 NCNN 导出目录。
- 叠加轮廓、半透明区域、质心、模型类别和置信度，按实例进行追踪。
- 默认通用权重识别 COCO 类别，不等于已经会识别六色比赛物料。
- 没有模型、模型不是分割任务或输出坐标错误时会报错；相机仍显示原始预览，不自动退回颜色算法。
- 旧配置加载后保留颜色采样、内参和平面映射，并补上 YOLO 默认设置。
- 当前不连接底盘或机械臂；通用模型即使检出红色物体，也不作为已验证物料定位。

## 1. Windows 准备模型

在项目根目录的 PowerShell 中执行：

```powershell
python -m venv --system-site-packages .venv-yolo
.\.venv-yolo\Scripts\python.exe -m pip install -r .\源码\vision_robot\requirements-yolo-export.txt
.\.venv-yolo\Scripts\python.exe .\tools\prepare_yolo.py --format ncnn --imgsz 320
```

`--system-site-packages` 可复用已安装的兼容 PyTorch/OpenCV；全新环境可创建普通隔离 venv，再安装完整依赖。不要随意覆盖已有项目环境。导出依赖单独列在 `requirements-yolo-export.txt`，树莓派只推理时不必安装 PNNX。导出工具会使用已安装的 PNNX，并在临时目录处理 Windows 中文路径。

输出位于 `源码/vision_robot/models/`：

- `yolo11n-seg.pt`：官方通用分割权重。
- `yolo11n-seg_ncnn_model/`：为指定输入尺寸导出的 NCNN 模型。
- `model-manifest.json`：模型文件和 SHA-256 校验值。

权重会按官方资源地址下载。`prepare_yolo.py --weights 路径/best.pt` 可导出自己的本地分割模型。只做 PyTorch 推理时使用 `--format pt`。

## 2. 树莓派独立环境

在树莓派上，从仓库根目录进入 `源码` 后执行：

```bash
cd 源码
python3 -m venv --system-site-packages .venv-yolo
.venv-yolo/bin/python -m pip install -r vision_robot/requirements-yolo.txt
```

若系统已有兼容的 PyTorch 和 OpenCV，项目环境可以复用。Ultralytics 在项目环境中的版本见依赖清单。空间不足或 pip 试图替换大量系统包时，先检查版本兼容性，不要盲目升级整套系统。

将模型文件放在 `源码/vision_robot/models/`，然后从 `源码` 目录启动：

```bash
sh vision_robot/launch.sh --detector yolo \
  --model models/yolo11n-seg_ncnn_model --imgsz 320
```

也可使用 `.pt` 路径，具体性能需要在本机实测。NCNN 导出尺寸与网页输入尺寸应保持一致；想改输入尺寸时，应先重新导出相应的固定尺寸模型，不能把已有固定尺寸模型任意改成其他尺寸。

页面仍为树莓派本机 `http://127.0.0.1:8765/`。Windows 的 SSH 隧道：

```powershell
ssh -N -L 18765:127.0.0.1:8765 用户名@树莓派地址
```

电脑打开 `http://127.0.0.1:18765/`。

## 3. 网页操作

1. 检查图像来源为实时 USB 相机，模型状态为 YOLO 分割。
2. “识别模型”里填写本地权重路径；相对路径以 `vision_robot/` 为基准，绝对路径对应运行服务器的设备。
3. 设置输入尺寸和置信度，点击“应用模型”。大输入更耗时，较低阈值会增加误检。
4. 检查实际描边是否贴合物体，而不只看类别文字或矩形范围。
5. 按原步骤采样六色；颜色采样只改善颜色判断，不训练 YOLO 的形状识别。
6. 设置工作区域和最小面积，继续相机内参与实际工作平面标定。
7. 只有换成针对实物训练并验证的模型后，才勾选“已针对实际物料训练并验证”。该选项只是你对模型用途的声明，不替代独立精度验证和手眼标定。

网页选择“旧颜色算法（对照）”可比较结果；它是显式切换，不会伪装成 YOLO。

## 4. 训练自己的物料分割模型

建议先训练单个 `material` 类，让分割模型负责物体边界，现有模块负责六色判断。只有颜色标签确实需要由模型学习时，才考虑六个独立类别。

### 数据采集

拍摄真实摄像头下的物料，覆盖不同位置、距离、旋转、亮暗面、反光、背景、单个/多个目标和部分遮挡。同时加入没有目标的背景样本。固定相机时，不要只拍同一位置的大量近乎相同帧。

把不同采集时段或摆放场景分到训练、验证、测试集；相邻视频帧应放在同一个分组，避免训练和测试高度重复而得到虚高分数。

### 标注格式

每个物体用多边形圈出可见区域，不能只标矩形框。典型目录：

```text
dataset/
  images/train/
  images/val/
  images/test/
  labels/train/
  labels/val/
  labels/test/
  data.yaml
```

`data.yaml` 示例，`path` 替换为实际数据目录：

```yaml
path: /absolute/path/to/dataset
train: images/train
val: images/val
test: images/test
names:
  0: material
```

对应图片的标签 `.txt` 每个实例一行，格式如下。坐标归一化到 0～1；这段是格式说明，不是可执行命令：

```text
class_id x1 y1 x2 y2 x3 y3 ...
```

### 训练与评估

在有合适 GPU 的电脑上更适合训练，树莓派侧主要做推理。以下为起始配置，数据量、轮次和输入尺寸应根据验证结果调整：

```bash
yolo segment train model=yolo11n-seg.pt data=/absolute/path/to/dataset/data.yaml imgsz=640 epochs=100
yolo segment val model=runs/segment/train/weights/best.pt data=/absolute/path/to/dataset/data.yaml split=test
```

除了检测/分割指标，还要检查实际轮廓误差、质心抖动、不同颜色漏检率、遮挡行为、处理延迟和丢帧。像素质心不自动等于真实抓取中心，毫米精度仍依赖标定与独立验证。

导出训练后的模型：

```bash
yolo export model=runs/segment/train/weights/best.pt format=ncnn imgsz=320
```

将结果目录复制到树莓派，在网页切换模型。保留旧模型和配置备份，先验证新模型再用于定位实验。

## 5. 运行与排查

- “没有任何目标”：先确认目标属于模型训练过的类别，查看置信度、面积上限和工作区域；不要默认是程序没有使用 YOLO。
- “只返回框，没有掩膜”：检查是否误用了普通检测权重，必须是分割模型。
- “掩膜未对齐原始画面”：检查导出方式和软件版本，程序拒绝静默缩放未验证的坐标。
- “相机有图，但分析不可用”：查看页面具体错误，检查模型文件、依赖、设备占用。
- “分析帧过期”：检查输入尺寸、散热、CPU 占用和推理后端；程序不会通过伪造时间戳让旧定位变成新定位。
- 重启项目：先定位旧视觉进程并正常停止，再通过 `launch.sh` 启动，避免重复占用相机。

## 6. 官方资料

- [YOLO 实例分割与输出](https://docs.ultralytics.com/tasks/segment/)
- [YOLO11 模型](https://docs.ultralytics.com/models/yolo11/)
- [NCNN 导出](https://docs.ultralytics.com/integrations/ncnn/)
- [树莓派部署](https://docs.ultralytics.com/guides/raspberry-pi/)
- [分割数据标注格式](https://docs.ultralytics.com/datasets/segment/)

在线文档可能以更新版本为例。本项目运行依赖以 `requirements-yolo.txt` 为准，任何预训练模型及框架的使用还应遵守相应项目许可。
