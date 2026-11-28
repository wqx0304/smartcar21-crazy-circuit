# 第 21 届全国大学生智能汽车竞赛 · 英飞凌疯狂电路组

本仓库公开参赛智能车的英飞凌 AURIX TC264D 固件与嘉立创 EDA 专业版硬件源工程。

| 目录 | 内容 |
| --- | --- |
| [`software/`](software/) | `S-Y` 固件工程，包含双核入口、任务调度、图像处理、转向与速度控制、外设驱动及调试代码。 |
| [`hardware/`](hardware/) | 原理图、PCB 和器件库所在的嘉立创 EDA 专业版工程，另附早期工程备份。 |

## 演示视频

https://github.com/user-attachments/assets/017ea3d3-8d7c-4aaf-8065-01831757cc45

## 固件

1. 安装 [AURIX Development Studio](https://www.infineon.com/design-resources/platforms/aurix-software-tools/aurix-tools/aurix-development-studio)。原工程使用 ADS 1.10.2 和 TASKING 工具链。
2. 在 ADS 中选择 **File → Import → General → Existing Projects into Workspace**，定位到 `software/` 并导入 `S-Y`。
3. 下载 [逐飞静态库 `zf_device_config.a`](https://gitee.com/seekfree/TC264_Library/raw/0853c2d60762aa149b3fe129b6e6dab81ddb6bd4/Seekfree_TC264_Opensource_Library/libraries/zf_device/zf_device_config.a)，放到 `software/libraries/zf_device/`，再构建 `Debug` 配置。工程使用的逐飞库版本见 [`version.txt`](software/libraries/doc/version.txt)，静态库详情见[软件许可证说明](software/NOTICE.md)。

摄像头使用 MT9V03X，姿态传感器使用 IMU660RC。应用入口位于 [`software/user/`](software/user/)，应用代码位于 [`software/code/`](software/code/)。如需启用 Wi‑Fi 调试，请在本地填写自己的网络和接收端配置。公开代码使用占位值。

## 硬件

在嘉立创 EDA 专业版开始页选择 **导入嘉立创 EDA（专业版）**，导入 [2026-07-12 17:37 源工程](hardware/21届疯狂电路组_2026-07-12-17-37.epro2)。该备份的编辑器版本为 `3.2.149.88089769`，工程包含 TC264 BTB 核心板、主驱一体板、调试板、电调和转接口等设计。早期快照位于 [`hardware/backups/`](hardware/backups/)。[嘉立创 EDA 导入文档](https://prodocs.lceda.cn/cn/import-export/import-lceda-pro/)

### 主驱一体三合一硬件

| PCB 布局 | 3D 预览 |
| --- | --- |
| [![主驱一体三合一硬件的 PCB 布局](hardware/images/main-drive-pcb-layout.png)](hardware/images/main-drive-pcb-layout.png) | [![主驱一体三合一硬件的 3D 预览](hardware/images/main-drive-pcb-3d.png)](hardware/images/main-drive-pcb-3d.png) |

## 许可证

- 本项目有权授权的固件源码采用 [GPL-3.0-or-later](software/LICENSE)。逐飞科技和英飞凌文件保留原有声明，详见[软件许可证说明](software/NOTICE.md)。
- 本项目有权授权的原理图、PCB 和自制库采用 [CERN-OHL-S-2.0](hardware/LICENSE)。第三方器件资料、模型和商标沿用各自条款。硬件源文件发布地址为本仓库的 [`hardware/` 目录](https://github.com/wqx0304/smartcar21-crazy-circuit/tree/main/hardware)。
