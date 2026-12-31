# 墨伴 InkMate —— 墨水屏桌面小工具完整打样包

一个**纯有线底座通讯（不做 Wi-Fi）、能录音、能翻待办/天气、自带旋钮番茄钟**的奶油白圆润风桌面小工具。本仓库包含从裸板打样、元器件采购、外壳 3D 打印、手焊组装、固件烧录到电脑控制软件的一整套可落地生产资料。

> **重要声明**：所有文件仅在本地生成和验证。**我没有替你向嘉立创/立创/3D 打印店提交任何订单或付款，没有上传任何工程文件到外部平台，也没有把你的博客或其他目录做任何改动。** 实物打板、买料、焊接、打印与上电联调由你在线下执行，过程中我可以根据你发回的万用表读数、日志和照片继续帮你远程排错。

---

## 1. 先看这五份指南（按这个顺序读）

| 顺序 | 文档 | 内容 |
|---|---|---|
| 1 | [docs/01_嘉立创下单与免费打板指南.md](docs/01_嘉立创下单与免费打板指南.md) | 免费打板规则与“通用券 vs EDA 专用券”完整答复、Gerber 直接下单步骤、修正后的 BOM 链接/编码与预算 |
| 2 | [docs/03_3D打印与参数脚本说明.md](docs/03_3D打印与参数脚本说明.md) | 7 个水密 STL/STEP 打印姿态与切片参数、五金配件、干涉与壁厚报告、CadQuery 参数脚本改图方法 |
| 3 | [docs/02_焊接与组装指南.md](docs/02_焊接与组装指南.md) | 严格按成品 PCB 核对的位号/孔位/丝印说明、焊接先后顺序、防反二极管/LED 方向、屏幕与麦克风接线、五金装配 |
| 4 | [docs/04_烧录与联调指南.md](docs/04_烧录与联调指南.md) | 一键烧录与手动救砖方法、上电前安全检查、五步联调打勾清单、常见故障速查表 |
| 5 | [docs/05_PC软件使用与开发说明.md](docs/05_PC软件使用与开发说明.md) | PC 软件各功能操作、录音导出与托盘/自启逻辑、隐私与网络说明、源码结构与测试重打包命令 |

---

## 2. 交付物目录地图

| 交付物 | 位置 | 状态 |
|---|---|---|
| **主机板 KiCad 工程**（原理图 + PCB） | `hardware/mainboard/mainboard.kicad_pro`（同目录 `.kicad_sch/.kicad_pcb`） | 完成，ERC 0、DRC 0 错 / 0 未连接 / parity 0 |
| **底座板 KiCad 工程** | `hardware/dock/dock.kicad_pro` | 完成，ERC 0、DRC 0 错 / 0 未连接 / parity 0 |
| **下单用 Gerber 压缩包**（直接传嘉立创） | `hardware/mainboard/mainboard_gerber.zip`、`hardware/dock/dock_gerber.zip` | 12 个平铺文件，含 PTH/NPTH 钻孔 |
| **BOM 采购清单** | 根目录 `BOM_全套采购清单.csv` + `hardware/*/BOM_*.csv` | LCSC 编码已核型号封装；位号与成品 PCB 1:1 对齐 |
| **PCB 渲染图与原理图 PDF** | `hardware/mainboard/mainboard_render_top.png` 等、`mainboard_schematic.pdf`、`dock_schematic.pdf` | 已导出 |
| **外壳 / 底座 / 旋钮帽 3D 打印模型** | `enclosure/stl/`（7 个 STL）与 `enclosure/step/`（零件 + 装配体 STEP） | 7 个 STL 全部 watertight=true，0 正体积干涉 |
| **参数化 3D 建模源码** | `enclosure/build_enclosure.py`（CadQuery 2.8）+ `hardware/inkmate_params.py` | 可直接运行重生成 |
| **外壳 / 底座预览图** | `enclosure/preview_*.png` | 已导出 |
| **ESP32-S3 固件源码** | `firmware/`（`src/`、`include/`、`platformio.ini`） | PlatformIO Arduino-ESP32 编译通过，零第三方库依赖 |
| **预编译固件与合并烧录包** | `firmware/release/inkmate_merged_8mb.bin`（及分件 bin、`manifest.json`） | esptool 镜像校验有效，适配 N8R8（8MB Flash） |
| **Windows 控制软件 exe** | **`pc_app/dist/InkMate.exe`**（约 78 MB 单文件） | 已实机启动桌面验证、内部资源自检通过 |
| **Windows 控制软件源码与测试** | `pc_app/`（PySide6 源码 + `tests/`）、`run_app.py`、`pc_app/build_exe.py` | pytest 12 项测试全部通过 |
| **全套采购预算快照** | `scripts/budget_summary.json` | 理论 ¥234.15 / MOQ 整包 ¥338.68（通用券 0 元板费前提） |

> 本地固件/PCB 备份安全提示：`scripts/final_clean_backups/` 保存了通过 DRC 的最终两板备份；**切勿运行 `scripts/build_skeleton.py`**（那是早期生成空白骨架的旧脚本，会把已布好线的成品 `.kicad_pcb` 覆盖回未布线状态）。

---

## 3. 关键设计参数速览

- **主控**：ESP32-S3-WROOM-1-N8R8（C2913201，8MB Flash + 8MB PSRAM）；Wi-Fi 关闭，底座触点有线传输。
- **底座与触点**：底座为 60×68×1.0mm 双层板 + 16P Type-C（HRO C165948，支持数据通讯/烧录，非纯供电 6P）+ 4 颗弹簧 Pogo 顶针（C55111288）+ 2 颗 Ø10×3mm 磁铁；机身背面为 **5V / GND / D+ / D-**（从左看背面间距 8mm）四颗齐平黄铜触点与配对铁片。
- **屏幕**：微雪 2.9 寸黑白 e-Paper V2（SSD1680，296×128），天气和中文待办由 PC 软件渲染成点阵缓存进 Flash，脱离底座可翻页。
- **电池与充电**：TP4056 500mA 充电 + PMOS/SS14 负载共享 + 防反接 MOS + ME6211C33 3.3V LDO；803450 锂电经 JST PH2.0 插座（带保护板），放到底座自动充电/供电。
- **录音**：正面右上橙色键短按启停 + 红灯常亮指示；INMP441 成品模块（L/R 接地左声道）16kHz/16bit 单声道 WAV 写 **32GB microSD（FAT32）**；侧面 Push-Push 敞口卡槽直接按弹取卡，序号递增防覆盖、单卷 3.8GB 自动分卷。
- **旋钮与蜂鸣器**：EC11 编码器翻页/调 1~99 分钟番茄钟/短按开始暂停/长按清零（或缓存页全刷），有源蜂鸣器到点三长声提醒（不自动进休息循环）；电池闲置 3 分钟无任务自动轻量休眠，按键唤醒。

---

## 4. 软件界面预览（打包 exe 真实运行截图）

![墨伴 InkMate 主界面（连接内置演示模拟器）](docs/screenshots/exe_overview_demo.png)
