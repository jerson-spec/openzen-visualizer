# OpenZen Visualizer

基于 [LP-Research OpenZen](https://bitbucket.org/lpresearch/openzen) 传感库（MIT License）二次开发的
Windows IMU 可视化工具，用于 LPMS-B2 的实时显示、姿态融合，以及固定路线或工位上的磁航向补偿实验。

上游 OpenZen 库保留在 `src/`、`include/`、`external/`、`cmake/`（仅保留本项目用到的部分：
核心库 + 依赖库，已移除 C#/Python 绑定、示例、测试、文档与 CI 配置）。

## 功能

- 自动扫描并优先连接经典蓝牙 SPP。Control Panel 显示采样配置和实测接收速率。
  经典蓝牙连续 3 秒无 IMU 数据时，程序保存并结束当前录制，在后台重连。
- 实时曲线：加速度 / 陀螺仪 / 磁力计（原始 + 校准 |B| 对比）/ 欧拉角
- 三个姿态融合滤波器并行运行与对比：Madgwick / 互补滤波 / EKF
- **磁力计椭球校准**（`visualizer/MagEllipsoidCalib.h`）：9 参数二次曲面线性最小二乘拟合，
  含 3D 点云视图、三正交平面投影、球面误差曲线、硬铁/软铁/各向异性等诊断指标、
  校准失效实时健康检测
- **Field Survey 网格磁扫描**（`visualizer/GuiRenderer.h`）：静止判稳（陀螺/加速度门控 +
  半窗收敛检验）+ 圆周平均航向 + 圈均值统计，一键记录 `field_survey.txt`，
  用于室内固定磁物体干扰场的逐格测量（后续磁场建图的数据来源）
- **Field Map 场图补偿**：加载离散格点场图，对活动格应用磁场补偿。磁指纹可自动选格，
  操作者可独立记录实际到站格点。
- **实验录制**：主日志和自动选格日志使用 UTF-16 LE 编码和 Tab 分隔，可在 Excel 中直接打开。

## 编译

需要 Visual Studio 2022 的 C++ 桌面开发工具、Windows SDK、CMake 3.14+ 和 Ninja。
在 x64 Native Tools Command Prompt 或已初始化 MSVC x64 的 PowerShell 中运行：

```powershell
cmake -S . -B build_verified -G Ninja -DCMAKE_BUILD_TYPE=Release -DZEN_BLUETOOTH=ON -DZEN_BLUETOOTH_BLE=OFF
cmake --build build_verified --target OpenZenVisualizer
```

产物位于 `build_verified/visualizer/`，运行时将 `OpenZenVisualizer.exe` 和 `OpenZen.dll` 放在一起。
首次配置需要联网从 LP-Research 的 Bitbucket 下载 Windows 串口和 USB 二进制依赖。
已有本地依赖源码时，可在配置命令中加上
`-DFETCHCONTENT_SOURCE_DIR_BINARY_LIBRARIES:PATH=<依赖源码的绝对路径>`，
指向包含依赖项目 `CMakeLists.txt` 的目录。

## 运行与采样配置

从 EXE 所在目录启动，程序在当前工作目录读写 `mag_calib.txt`、`mag_field_map.txt`、
`field_survey.txt` 和实验日志。使用某一份冻结场图时，将对应地图和标定文件放在同一工作目录。

```powershell
Set-Location build_verified/visualizer
.\OpenZenVisualizer.exe
```

| 参数 | IMU 输出 |
| --- | --- |
| 默认，或 `--rate 50 --profile 9axis` | 50 Hz，九轴 32 位 |
| `--rate 100 --profile 9axis` | 100 Hz，九轴 32 位 |
| `--rate 100 --profile 9axis16` | 100 Hz，九轴 16 位 |
| `--rate 50 --profile full` | 50 Hz，含固件姿态等额外字段 |

九轴模式保留加速度、陀螺仪和磁力计，姿态由上位机滤波器计算。
100 Hz 全量输出因经典蓝牙下有严重缺帧记录，启动时会拒绝该组合。

## 场图与录制

1. 采新地图时，在 **Field Survey** 用 **Mark (F9)** 记录各格，再在 **Field Map** 使用 **Build from field_survey.txt** 建图。使用已有地图时，加载对应的地图和标定。
2. 在 **Data Recording** 开始录制。测试磁指纹时，保持 **Field Map** 展开并开启自动选格。到站停稳时，从 **Actual cell** 选择真实格点，再点 **Mark arrival**。离站前点 **Start moving**，到下一站再点 **Mark arrival** 结束移动段。
3. 停止录制后，通过两个同名日志的 `HostElapsed(s)` 对齐采样数据和到站事件。

| 文件 | 内容 |
| --- | --- |
| `imu_data_*.txt` | 48 列采样数据，包含帧计数、磁更新状态、活动格索引和补偿前后航向。末尾列出实收速率、缺帧率和最长连续缺帧数。 |
| `imu_data_*_auto.txt` | 有自动选格、离站或到站事件时创建。`moving` 行的 `TrueCell` 是离开的格点，移动中 `decision` 行的 `TrueCell` 留空。下一条 `arrival` 记录到达格点。自动判定在移动期间继续记录。 |

需要独立 Excel 工作表时，可在录制摘要中使用 **Export for Excel**，
或执行 `.\OpenZenVisualizer.exe --export-excel LOG.txt` 生成 SpreadsheetML `.xml`。
实验日志、场图、标定文件和构建产物应独立归档。

## 一维磁序列实验

1. 加载有效的磁力计标定，关闭自动选格和场图补偿。参考趟和测试趟使用同一份标定。
2. 在 **Data Recording** 勾选 **Record 1D route stations**。选择 **Reference** 或 **Test**，设置起始刻度、站距和方向，再开始录制。
3. 每次滑到刻度并停稳后点击 **Mark station**，再静止约 2 秒。界面按站距自动推进下一站的坐标，可在标记前校对。每趟录一个主文件，停录后同时保留同名 `_route.txt`。若漏标或错标导致间距不一致，单独重录该趟。
4. 以不同文件存放参考趟和测试趟。用 Node.js 运行下列命令，可重复传入 `--reference` 或 `--test`。每个 `_route.txt` 旁需要保留同名主日志，`--out` 指定一个新的结果目录。

```powershell
node tools/route_1d.mjs --reference PATH_TO_REFERENCE_route.txt --test PATH_TO_TEST_route.txt --out PATH_TO_RESULTS
```

脚本取标记后 0.5 至 1.5 秒内的有效静止样本构建磁场模长曲线，并比较单站匹配与连续三站匹配。输出包括参考曲线、逐站质量和估计结果、各方法的误差摘要。测试站坐标用于评分，匹配使用磁场模长和设定的相对步长。

## License

上游 OpenZen 部分遵循其原始 MIT 许可（见 [LICENSE](LICENSE)，Copyright LP-Research Inc.）；
`visualizer/` 目录为本项目新增代码。
