# 功能板与 MaixCAM 版本管理

两个项目共用 Git 仓库，各自维护版本号和发布包。源码仍在原目录修改。每个发布标签固定一个 Git 提交，打包工具按该提交中的文件清单导出。两个标签可以指向同一提交，发布包按各自清单收录源码、产物及共享依赖。

| 项目 | 最新标签 | 发布内容 |
|---|---|---|
| 功能板 | `firmware/v1.1.0` | KEY1 跑图新增 CN4 和 CN8 扫码选项，保留默认 CN2。发布包含三组 HEX 与对应 ELF、源码和测试，另附独立台架串口桥。[v1.1.0 说明](功能板/v1.1.0.md) · [v1.0.1 说明](功能板/v1.0.1.md) · [v1.0.0 说明](功能板/v1.0.0.md) · [文件清单](功能板/files.txt) |
| MaixCAM | `maixcam/v1.1.0` | 新增独立 CN8 扫码发送与 UART1 回环诊断，比赛视觉预览显示二维码内容。[v1.1.0 说明](MaixCAM/v1.1.0.md) · [v1.0.0 说明](MaixCAM/v1.0.0.md) · [文件清单](MaixCAM/files.txt) |

以下命令在整车工作区根目录运行，需要 Git 和 Python 3。发布包位于 `output/版本发布/`。每个 ZIP 保留源码相对路径、该版文件清单与发布说明。说明中指向历史设备备份、旧原稿和原始赛规的链接在完整工作区中查阅。

## 查版本、取旧版

```powershell
git tag --list 'firmware/v*' --sort=-v:refname
git tag --list 'maixcam/v*' --sort=-v:refname
git show --no-patch firmware/v1.0.0
python -B 版本管理/release.py export firmware v1.0.0
python -B 版本管理/release.py export maixcam v1.0.0
```

导出从标签读取内容，即使正在改下一版也可取回旧版。工具打印提交号、ZIP 的 SHA-256 和输出路径。用 `--out 目录` 可指定其他位置。可以在独立目录解压验证，无需切换当前工作区。

已发布的版本可从 [GitHub Releases](https://github.com/csy5522522/Car1.0.0/releases) 下载组件 ZIP。GitHub 自动生成的源码归档包含标签对应的整仓源码，组件 ZIP 按文件清单打包。

回退功能板时选取同版跑图 HEX 与 ELF，串口桥 HEX 用于独立台架。回退 MaixCAM 应用前保存设备上的实测标定与模型，再按该版入口恢复应用文件。首版 ZIP、设备应用备份和完整系统镜像各自覆盖的范围见组件发布说明。

## 发布下一版

修复且保持兼容时递增末位，如 `v1.0.1`；增加兼容功能时递增中位，如 `v1.1.0`；协议或配置出现不兼容变更时递增首位，如 `v2.0.0`。两个项目可独立升级。工作台内部版本、MV1 协议号、MaixPy 版本及整车旧预发布号沿用各自的编号。

以功能板 v1.0.1 为例：

1. 在原源码目录修改，在独立构建目录生成本次要交付的 HEX 与配套 ELF，按该版说明运行测试。将选定产物放回清单对应路径。增加、改名或移除依赖时更新 `版本管理/功能板/files.txt`，每行一个从工作区根目录起算的文件路径。对已有 Git 跟踪文件的删除使用 `git rm -- 路径`。
2. 新建 `版本管理/功能板/v1.0.1.md`，记录本次变化、适用硬件与入口、构建命令、产物校验和实测状态。保留历史说明。
3. 执行以下命令，检查暂存差异后提交，再创建标签和 ZIP：

```powershell
git --literal-pathspecs add -f --pathspec-from-file=版本管理/功能板/files.txt
git add -- 版本管理/功能板/files.txt 版本管理/功能板/v1.0.1.md
git diff --cached --stat
git commit -m "功能板 v1.0.1"
python -B 版本管理/release.py publish firmware v1.0.1
```

MaixCAM 使用目录 `版本管理/MaixCAM/`，发布命令为 `python -B 版本管理/release.py publish maixcam v1.0.1`。共享模块有改动时，分别验证受影响的项目，再为需要交付的项目打标签。查看跨版本差异可运行 `git diff firmware/v1.0.0 firmware/v1.0.1 -- 源码/功能板跑图`，或用两个 MaixCAM 标签比较对应入口及共享目录。

将提交和本次标签一起推到 GitHub，例如 `git push --atomic origin main firmware/v1.1.0 maixcam/v1.1.0`。在 GitHub Releases 为每个组件标签上传对应的 ZIP，并附上打包工具打印的 SHA-256。

Git 默认忽略工作区内的设备数据、旧固件和临时目录；上例按单文件清单显式纳入共享源码、模板或选定二进制。发版工具会检查清单文件及发布说明已经提交，并拒绝复用已有标签。若标签已创建但写 ZIP 时中断，使用 `export` 重新生成即可。
