# Astra 入库规划协议 v1

[ADR 0014](adr/0014-model-led-parking.md) 将入库方案和驾驶控制分开。这里验证从一次停稳观测到一份候选方案的接口。通过协议检查后仍须复核现场、整条轨迹、换向、折叠边界、扫掠和停车余量。当前没有接通这一步，[ParkingSession](../src/parking.hpp) 对运动方案保持制动并报 `ASTRA_UNVERIFIED`。补视角和保持停车分别报 `VIEW_LOST` 和 `ASTRA_STOP`。自由文本只供解释，不触发动作。

## 离线复现

在仓库根目录使用 Python 3.10+ 标准库。样例为[合成观测和六份回复](../tests/astra-protocol.json)。工具不读密钥、不联网。第一条打印直倒、前拉后倒、多次换向、阶段停车、补视角和保持停车的判断。第二条展示[提示词](../tools/astra-plan-prompt.txt)和请求，排除参考回复。另可用 `--stream build/astra/reply.sse` 对照同一请求检查本地保存的流。

```powershell
python -B -m tools.astra_plan tests/astra-protocol.json
python -B -m tools.astra_plan tests/astra-protocol.json --input
ctest --test-dir build/vs -C Release -R 'astra_(offline|protocol|session)' --output-on-failure
```

按 [README](../README.md#构建和自动验证) 构建。找到 Python 时，`astra_protocol` 将同一批样例及变体经本地传输替身交给 [C++ 后台](../src/astra.cpp)，逐项与 [Python](../tools/astra_plan.py) 和预期值核对。该测试还检查货场旋转、上轮结果与证据保留。`astra_session` 验证等待、撤权、现场变化和拒启。这里没有测量模型准确率、实际可行性或游戏停靠认可。

## 请求和数据范围

[Request](../src/astra.hpp) 绑定本次已核实的 Scene、停车框、停稳画面和同步遥测。实例、入库尝试、观测序号、绝对时间、货场原点与坐标转换留在本地。会话另核对任务、车组、标定版本和视角。

`Request::planningInput()` 生成下列**仅供离线验证**的 JSON。默认离线。现有 HTTP 入口仍需单独启用，只发送遮罩画面、视角、牵引车相对挂车的位置、铰接角和速度，仅请求停车类判断。它不发送扩展规划输入。正式允许清单不变。旧[只读实验](lyon-astra.md)的 `strategy` 无法生成方案。

| 字段 | 含义 |
| --- | --- |
| `version, units, frame, reference` | 固定为 `1`、`"m,rad"`、`"target"`、`"trailer_sdk"` |
| `target_id, target, view, marker` | 本次已核实的车位编号、目标位姿 [0,0,0]、视角编号、画面六角和方向。不能用历史终点代替 |
| `frame_delay_us, truck, trailer, articulation_rad, speed_mps, axle_rad` | 画面晚于遥测的微秒数（0 至 200000）、牵引车后轴与挂车 SDK 位姿、铰接角、有符号速度（前进为正，绝对值至多 0.02 m/s）、末轴角 |
| `yard, obstacles, unknown` | 货场边界框、障碍框数组和未知区框数组。各框为 [x,y,航向,半长,半宽] |
| `limits` | 轴距、铰接点偏移、挂车有效轴距、最大转角与转角速度、可恢复角与硬限、余量及停车距离。车身框 bodies 为 [是否挂车,前向偏移,左向偏移,半长,半宽] |
| `error, missing, remaining_s` | 目标位置和方向误差、缺测项列表、同一次尝试剩余秒数（至多 180） |
| `arrival` | 由本地 [atTarget](../src/motion.hpp) 采用的纵向、横向、航向和铰接角容差。模型无权覆盖 |
| `previous` | 首轮为 null。到达时 result=arrived，actual 和 expected 各为 [x,y,挂车航向,铰接角]。拒绝时 result=rejected，给出动作序号 action（从 1 起，整轮拒绝为 0）、原因 reason、冲突点 conflict_m 和欠缺余量 shortfall_m。未知冲突点或余量填 null。可附所需余量 required_m、可用余量下界 available_m 和缺测项 missing |

位姿为 [x,y,航向]，用米和弧度，逆时针为正。以货场中的目标挂车 SDK 参考点 T 为原点，目标航向 θ 为 +x，左侧为 +y。货场点 P 的局部坐标为 R(−θ)(P−T)，局部航向为 wrap(航向−θ)。回复中的局部停稳点 p 转回 T+R(θ)p，航向为 wrap(θ+局部航向)。R 是二维旋转。铰接角为 wrap(牵引车航向−挂车航向)，wrap 归一到 [−π,π)。画面角度不参与此变换。

## 回复和拒绝

只接收一个 JSON 对象，禁止重复字段、额外字段和控制指令。回显协议四个常量、view 和 target_id，给出 kind、非空 reason 和 evidence。只读停车类判断可省略 target_id，提供时必须一致。

- `full` 和 `stage` 必须给非空有序 actions。每项严格包含 direction（forward 或 reverse）、x_m、y_m、heading_rad 和 articulation_rad。位置取停稳时的挂车 SDK 参考点，航向为挂车航向。点须在货场内，航向在 ±π 内，铰接角绝对值小于车辆硬限。
- `full` 最后一站的纵横向误差绝对值分别不超过 0.23 和 0.22 m，航向误差不超过 0.045 rad，铰接角绝对值小于 0.48 rad。`stage` 另需非空 improvement 和非空字符串数组 recheck。
- `more_views` 和 `hold` 不得带 actions 或阶段字段。

evidence 含 status、corners、front_rad、conflict、obstacles 和 unknown。1920×1080 画面左上为原点，右下为正。弧角为不重复的 [x,y]。complete 恰好六点，partial 1 至 6 点，ambiguous 至多 12 点，none 和 unknown_view 无点。画面方向从尾端指向牵引车端，向右为零、逆时针为正，非完整或方向未知填 null。障碍和未知区保留画面内的 [x,y,宽,高] 框。运动方案要求完整框、方向已知、无冲突，六点在 6 px 内一一对应，方向误差不超过 0.10 rad。保留风险证据不代表空间可通行。

流式输入每个 SSE 事件只接受一行 data，以空行结束。必须唯一完成，模型为 `gpt-6.3-astra`，完成状态为 completed，除推理项外只取唯一消息的唯一 output_text。不得从增量或自由文本拼出方案。

| 拒因 | 检查位置 |
| --- | --- |
| ASTRA_STREAM、ASTRA_JSON、ASTRA_LEGACY | 流不完整或不唯一、非法或重复字段 JSON、旧策略 |
| ASTRA_FIELDS、ASTRA_VERSION、ASTRA_UNITS、ASTRA_FRAME、ASTRA_REFERENCE | 字段集合、版本、单位、坐标系、参考点 |
| TARGET_CHANGED、VIEW_LOST、ASTRA_EVIDENCE | 目标编号或停车框不符、视角不符、画面证据无效 |
| ASTRA_REASON、ASTRA_STAGE、ASTRA_ACTIONS、ASTRA_ACTION | 缺少依据、阶段条件无效、动作列表无效、动作结构或方向错误 |
| ASTRA_NUMBER、ASTRA_RANGE、ASTRA_ENDPOINT | 非有限或非数值、姿态超限、全程终点与本地目标冲突 |
