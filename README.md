# 力反馈手眼协调智能抓取机器人

K230 视觉端检测目标，根据已知目标宽度估算距离，结合图像中心偏移和相机俯仰角计算抓取坐标。瑞萨主控端包含机械臂运动控制、电机驱动、传感器采集和蓝牙控制代码。

## 项目展示

[查看机器人演示视频（MP4）](./视频演示.mp4)

![机器人项目照片一](./4c621efea705040e8b0d6139a2e34b3f.jpg)

![机器人项目照片二](./8f0b95b5f295e014b98bb899304d937e.jpg)

## 仓库结构

| 路径 | 内容 |
| --- | --- |
| [视觉代码/nandistance6.py](视觉代码/nandistance6.py) | K230 板端检测、标定、滤波和串口发送 |
| [主控/First](主控/First) | e² studio 工程，包含 FSP 配置、FreeRTOS 和固件源码 |
| [主控/First/src](主控/First/src) | 机器人控制逻辑、硬件驱动和 K230 数据解析 |
| 根目录 DOCX | 项目设计文档 |

## 主控固件

在安装 Renesas FSP 6.5.0 的 e² studio 中，使用 Existing Projects into Workspace 导入 `主控/First`，选择 Debug 配置并构建。项目文档文件名标注 RA6M5，但仓库内 [configuration.xml](主控/First/configuration.xml) 配置的是 **RA8P1（R7KA8P1KFLCAC，Cortex-M85）**。下载固件前请核对实物芯片及引脚配置。使用 RA6M5 需要先移植工程。

## 运行视觉端

1. 在 K230 上准备提供 `libs.PlatTasks`、`libs.PipeLine`、`libs.Utils`、`media` 和 `machine` 的兼容 CanMV 环境。
2. 将检测模型部署包放入 SD 卡目录 `/sdcard/mp_deployment_source2/`。脚本读取其中的 `deploy_config.json`，再按其 `kmodel_path` 加载模型。仓库未附带模型，需要另行准备。
3. 根据目标实际宽度设置 `TARGET_REAL_WIDTH`（默认 0.039 米），按安装位置调整相机内参、俯仰角和坐标偏移，然后在板端运行 `nandistance6.py`。串口日志会显示发送的毫米坐标。

## 串口联调

视觉端使用 UART2（引脚 5 为 TX，引脚 6 为 RX），115200 波特率、8N1。发送帧共 15 字节，依次为帧头 `AA 55`、三个小端 float32 坐标（X 水平、Y 深度、Z 高度，单位毫米）和一字节校验和（此前所有字节之和的低八位）。

**当前两端协议需要统一。** 视觉脚本发送二进制帧，而 [k230_parser.c](主控/First/src/k230_parser.c) 解析文本坐标。联调前需修改发送端或接收端，使双方使用同一种帧格式。

## 许可

请参阅 [LICENCE](LICENCE)。第三方组件沿用各自的许可声明。
