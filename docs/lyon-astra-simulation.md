# 里昂 Astra 闭环仿真

## 复现

按 [README](../README.md) 准备 MSVC x64、SCS SDK 和 OpenCV。运行带模拟 SDK 的整套 CTest，以及需要查看逐场结果时的详细命令。

```powershell
cmake -S . -B build/ticket36 -G "Visual Studio 17 2022" -A x64 -DSCS_SDK_ROOT=C:/sdk/scs_sdk_1_17 -DOpenCV_DIR=C:/opencv/build
cmake --build build/ticket36 --config Release --parallel
ctest --test-dir build/ticket36 -C Release --output-on-failure
ctest --test-dir build/ticket36 -C Release -V -R '^(parking_astra_.*|simulation_astra_local|simulation_lyon|astra_session)$'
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
- `simulation_lyon` 中的八个里昂起点、镜像、微扰和封路继续用于本地虚拟时间闭环。它保留原有的历史停车参考作为回归真值。原生模型测试另运行来自 #3076 的数值起点探查，将起点投到合成场地，模型收到的是本次合成停车框。该起点的全程和较短倒车阶段方案均达搜索节点上限，第三次回复保持停车，零行驶和零换向。另一次只要求沿当前航向前拉 1.6 m，实际行驶约 1.598 m，后台在第二轮收到实测停稳姿态后保持停车，终态为 `ASTRA_STOP`。这两次均无完成停靠。其余七个历史起点只覆盖本地虚拟时间闭环。
- `astra_session` 用例分别核对重复被拒、180 秒共用预算、倒计时中再次遇阻、轮角异常、暂停、撤权及停靠认可打断二轮等待。这些会话测试直接注入观测或状态，用于精确确定因果和拒绝条件。
- 真实 Astra 只读实验单列在[实验记录](lyon-astra.md)。此处采用测试回复。实机车组动态响应、货场标定、现场视角、提示时序及真实自动入库仍待实机验收。
