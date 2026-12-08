# 源码导航

| 目录或入口 | 用途 |
| --- | --- |
| [功能板跑图](功能板跑图/README.md) | STM32F407 跑图固件、构建、烧录说明与停车日志读取 |
| [competition](competition/) | 比赛流程、底盘与雷达适配、视觉与机械臂接口及配置样例 |
| [vision_robot](vision_robot/README.md) | 视觉工作台、相机标定和任务模拟 |
| [run_course.py](run_course.py) | 跑图规划入口，实车运行前先预览 |
| [chassis_test.py](chassis_test.py) | 底盘串口点动 |
| [chassis_readback.py](chassis_readback.py) | 仅发送查询帧的底盘参数回读 |
| [chassis_swd_readback.py](chassis_swd_readback.py) | 通过 ST-LINK 核对底盘身份和备份 Flash |
| [vision_app.py](vision_app.py) | 视觉工作台入口 |

从仓库根目录进入 `源码` 后，可以离线预览底盘试跑和模拟比赛流程：

```sh
python -B -m competition.chassis_trial plan --to center
python -B -m competition simulate --start 1 --task 156+123+516+231
```

底盘预览读取 Python 示例配置。左线出发的三个点位由 [F407 构建说明](功能板跑图/README.md) 中的 `--to-center` 生成。

相机和比赛的依赖分别见 [视觉依赖](vision_robot/requirements.txt) 和 [比赛依赖](competition/requirements.txt)。只做串口或 SWD 诊断时，可用 `python -m pip install -r requirements-diagnostics.txt` 安装依赖。
