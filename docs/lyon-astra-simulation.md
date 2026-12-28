# 里昂 Astra 闭环仿真

## 复现

按 [README](../README.md) 准备 MSVC x64、SCS SDK 和 OpenCV。运行带模拟 SDK 的整套 CTest，以及需要查看逐场结果时的详细命令。

```powershell
cmake -S . -B build/ticket36 -G "Visual Studio 17 2022" -A x64 -DSCS_SDK_ROOT=C:/sdk/scs_sdk_1_17 -DOpenCV_DIR=C:/opencv/build
cmake --build build/ticket36 --config Release --parallel
ctest --test-dir build/ticket36 -C Release --output-on-failure
ctest --test-dir build/ticket36 -C Release -V -R '^(parking_astra_.*|simulation_astra_.*|simulation_lyon|astra_session)$'
```

每个原生宿主场景在 `build/ticket36/Release/host-parking_astra_*` 下保存独立结果。`astra-summary.json` 包含墙钟耗时、回复轮数、实际换向数、最小静态净空、行程及终态位姿误差。`astra-rounds.jsonl` 只摘取模型审核及方案验证的结构化事件，保留尝试、轮次、观测、动作和实测停车误差。失败用例在同一目录留下 `astra-failure.txt`。`build/ticket36/astra-local-baseline.json` 记录同一合成场地、初始车组和目标条件下的自由搜索对照。其时间为虚拟车辆时钟，模型用例使用原生宿主的墙钟，两项仅分别作为对应环境的耗时。

```powershell
Get-ChildItem build/ticket36/Release -Recurse -Filter astra-summary.json |
  Get-Content | ConvertFrom-Json | Sort-Object scenario
Get-ChildItem build/ticket36/Release -Recurse -Filter astra-failure.txt
```

## 一次运行的对照

| 路径 | 耗时（秒） | 请求 | 换向 | 最小静态净空（米） | 最终车位位置误差（米） | 终态 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 同场本地自由搜索 | 10.120 | 0 | 0 | 5.909 | 0.026 | 对正并驻车 |
| 模型直倒 | 9.781 | 1 | 0 | 6.077 | 0.194 | 完成 |
| 模型三次换向 | 36.094 | 1 | 3 | 6.082 | 0.199 | 完成 |
| 实测左偏后继续前拉 | 29.516 | 2 | 1 | 6.075 | 0.201 | 完成 |
| 实测右偏后直接倒车 | 20.344 | 2 | 1 | 6.081 | 0.207 | 完成 |
| #3076 仅前拉阶段 | 7.391 | 2 | 0 | 2.813 | 25.480 | 模型要求停车，驻车已确认 |

## 覆盖

- 模拟 SDK 宿主加载真实的模拟构建 DLL。后台通过真实管道读写指令，实际 SDK 输出驱动车组、挡位、驻车和双轮角反馈。独立 Euler 车组共用于虚拟时间自由搜索。模型传输替身仅编入测试后台，返回协议原始 SSE。
- 当前目标由合成 1080p 画面的六个弧角和单独编写的货场标定确定。输入车组使用首期牵引车和挂车的数值几何。地面、障碍、车身外形、末轴响应和制动为合成。原生宿主不渲染自车遮挡或复刻真实货场。
- 原生用例覆盖直倒、左右小角度、前拉后倒、三次换向、窄通道。两个分阶段用例共享首段，通过连续模拟横移获得方向相反的实测偏差。下一轮用实测值和剩余预算选择直接倒车或再次前拉。全程始终只有一次启动和授权。
- 原生拒绝用例核对第二段受阻后的零运动、后续保持停车、相邻框、黑色未知区、断联、玩家退出后收到旧回复，以及大角度跟踪饱和后的停车。所有成功用例均须等待虚拟的游戏停靠认可并收到实际驻车输出。
- `simulation_lyon` 中的八个里昂起点、镜像、微扰和封路继续用于本地虚拟时间闭环。它保留原有的历史停车参考作为回归真值。原合成场地的两项 #3076 探查继续保留。全程和较短倒车阶段均达搜索节点上限，替身随后要求保持停车。另一次前拉约 1.598 m 后在实测停稳姿态下重新请求，终态为 `ASTRA_STOP`。
- `astra_session` 用例分别核对重复被拒、180 秒共用预算、倒计时中再次遇阻、轮角异常、暂停、撤权及停靠认可打断二轮等待。这些会话测试直接注入观测或状态，用于精确确定因果和拒绝条件。
- 真实 Astra 只读实验单列在[实验记录](lyon-astra.md)。此处采用测试回复。实机车组动态响应、货场标定、现场视角、提示时序及真实自动入库仍待实机验收。

## 八个历史起点同场对照（#36）

`parking_astra_lyon_{full,stage}_<观测编号>` 将历史录制中的初始车组位置、朝向和铰接角统一转换到同一个较宽的合成场地。合成车位来自本次生成的六角画面和投影，规划请求不含历史停车姿态或路径。两种宿主策略及 `simulation_astra_lyon_local` 使用相同的车组几何、初始位姿、场地和车位。场地范围为横向 ±72 m、纵向 −55 至 11 m。地面、车位尺寸、车身外包络、轮角动力学、制动及初始轮角为合成参数。原有窄位、直倒、换向及故障用例使用各自场地。

全程替身首先提交直倒方案。阶段替身根据当前请求给出的挂车 SDK 位姿提出 1.6 m 前拉。重新规划时检查仍在原时限内，并核对上一段的预期与实测停姿和本轮姿态。前拉到达后才提交倒至车位的方案。规划或执行反馈拒绝时，替身请求保持停车。原生宿主通过真实输入插件和后台管道闭环推进合成车组，只在识别到模拟游戏本次停靠认可并确认驻车后记录 `COMPLETED`。

本地自由搜索的逐场结果写入 `build/ticket36/astra-lyon-local.jsonl`。宿主结果与逐轮反馈在 `Release/host-parking_astra_lyon_*` 的 `astra-summary.json` 和 `astra-rounds.jsonl` 中。摘要按起点和策略包含用时、回复数、换向、最小静态净空、行程、终点误差和终态。宿主用墙钟，本地用虚拟车辆时钟。实机运动、货场标定、提示和碰撞证据待独立现场验收。

```powershell
Get-Content build/ticket36/astra-lyon-local.jsonl | ConvertFrom-Json
Get-ChildItem build/ticket36/Release -Directory -Filter 'host-parking_astra_lyon_*' |
  Group-Object { $_.Name -replace '-\d+-\d+$', '' } | ForEach-Object {
    $run = $_.Group | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    $summary = Join-Path $run.FullName 'astra-summary.json'
    if ((Test-Path (Join-Path $run.FullName 'astra-failure.txt')) -or !(Test-Path $summary)) {
      Write-Warning "$($run.Name) 缺少有效摘要，请核对失败记录"
    } else {
      Get-Content $summary | ConvertFrom-Json
    }
  } | Sort-Object start_observation, strategy
```

### 一次同场运行

| 路径 | 结果 | 用时（秒） | 每起点回复数 | 换向 | 最小静态净空（米） | 终点位置误差（米） |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 本地自由搜索 | 8 个起点对正驻车 | 23.080–153.880 | 0 | 0–2 | 0.925–6.994 | 0.026–0.181 |
| 宿主全程直倒 | 8 个起点零行驶，`ASTRA_STOP` | 0.313–0.547 | 2 | 0 | 2.061–24.571 | 17.882–75.550 |
| 宿主分阶段 | 7 个起点前拉 1.587–1.598 m，随后驻车，`ASTRA_STOP` | 7.422–7.719 | 3 | 0 | 2.061–24.035 | 19.407–74.320 |
| 宿主分阶段 #1165 | 首段拒绝，零行驶，`ASTRA_STOP` | 0.438 | 2 | 0 | 15.466 | 36.269 |

#195 的全程和前拉后倒车均为 `NO_SAFE_PLAN`。其余七个起点的全程回复均触及 `PLAN_NODE_LIMIT`，其中 #1165 的首个前拉阶段也触及上限。其余六个已前拉起点的后续倒车同样触及上限。已有合成的左右偏差用例检验根据实测偏差改选路线。这八个起点使用固定的后续倒车探查，16 次宿主运行均未完成停靠。

本地自由搜索以控制器的到达容差通过，航向允许至 0.045 rad。宿主模拟游戏还要求航向误差小于 0.04 rad，位置和铰接阈值也更严格，并须收到停靠认可与驻车反馈。按各自判据报告结果。
