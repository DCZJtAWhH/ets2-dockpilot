# Astra 入库规划协议 v1

[ADR 0014](adr/0014-model-led-parking.md) 将入库方案和驾驶控制分开。[ParkingSession](../src/parking.hpp) 确认连续停稳后请求方案，用新的同步观测核对任务、目标车位、车组位姿、弧角及占用，整条轨迹验证与起步前复核通过后才执行。全程方案的正常换向沿用已验证动作。阶段停稳、偏差或验证拒绝后沿用原尝试及剩余时间再次请求，等待中保持制动。保持停车报 `ASTRA_STOP`。补视角最多切换一次，等待新帧重新确认目标后再次请求。缺少标定、新视角无法确认目标或再次请求补视角时报 `ASTRA_VIEW_UNAVAILABLE`。自由文本只供解释。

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

默认离线。外发许可独立于入库启动键。玩家同意地址和以下字段后，为后台进程设置 `DOCKPILOT_ASTRA_OPENAI=1`、`DOCKPILOT_ASTRA_ENDPOINT`（完整 HTTPS Responses 地址，路径以 `/responses` 结束）、`DOCKPILOT_ASTRA_FIELDS` 和本机 `DOCKPILOT_ASTRA_KEY`。字段清单必须精确匹配。缺少权限、地址变化或新增未经许可的字段均保持停车。地址禁止附带账号、查询参数和片段，客户端禁止重定向，并采用 `store:false`。后台只读取进程环境变量。

字段许可包括逐视角标定地面内、去除左右界面的 1920 × 1080 脱敏画面及下表 JSON 内容。[档案](world.md)须逐视角独立复核遮罩内没有镜面、界面或私人信息。只发送车位局部坐标、必要观测和结构化反馈。持有测试配置不授予正式驾驶权限。旧[只读实验](lyon-astra.md)的 `strategy` 无法生成方案。

```powershell
$env:DOCKPILOT_ASTRA_FIELDS = @(
    'masked_image,version,units,frame,reference,target_id,target,view,frame_delay_us,marker'
    'truck,trailer,articulation_rad,speed_mps,axle_rad,yard,obstacles,unknown,limits,arrival,error,missing,remaining_s,previous'
    'marker.corners,marker.front_rad,limits.wheelbase_m,limits.hitch_m,limits.drawbar_m,limits.max_steer_rad'
    'limits.steer_rate_rad_s,limits.recoverable_rad,limits.hard_rad,limits.margin_m,limits.stop_m,limits.bodies'
    'arrival.longitudinal_m,arrival.lateral_m,arrival.heading_rad,arrival.articulation_rad,error.position_m,error.heading_rad'
    'previous.result,previous.actual,previous.expected,previous.action,previous.reason,previous.conflict_m'
    'previous.shortfall_m,previous.required_m,previous.available_m,previous.missing,previous.failed_action'
    'previous.space_change,previous.space_change.occupied_added,previous.space_change.occupied_removed'
    'previous.space_change.unknown_added,previous.space_change.unknown_removed,previous.stop_error'
) -join ','
```

| 字段 | 含义 |
| --- | --- |
| `version, units, frame, reference` | 固定为 `1`、`"m,rad"`、`"target"`、`"trailer_sdk"` |
| `target_id, target, view, marker` | 本次已核实的车位编号、目标位姿 [0,0,0]、视角编号、画面六角和方向。不能用历史终点代替 |
| `frame_delay_us, truck, trailer, articulation_rad, speed_mps, axle_rad` | 画面晚于遥测的微秒数（0 至 200000）、牵引车后轴与挂车 SDK 位姿、铰接角、有符号速度（前进为正，绝对值至多 0.02 m/s）、末轴角 |
| `yard, obstacles, unknown` | 货场边界框、障碍框数组和未知区框数组。各框为 [x,y,航向,半长,半宽] |
| `limits` | 轴距、铰接点偏移、挂车有效轴距、最大转角与转角速度、可恢复角与硬限、余量及停车距离。车身框 bodies 为 [是否挂车,前向偏移,左向偏移,半长,半宽]，牵引车偏移相对后轴，挂车偏移相对 SDK 参考点 |
| `error, missing, remaining_s` | 目标位置和方向误差、缺测项列表、同一次尝试剩余秒数（至多 180） |
| `arrival` | 本地档案的纵向、横向、航向容差和最终绝对铰接角上限，模型无权覆盖。逐动作铰接角容差留在本地档案，不进入 v1 请求 |
| `previous` | 首轮为 null。到达时 result=arrived，actual 和 expected 各为 [x,y,挂车航向,铰接角]。拒绝时 result=rejected，给出动作序号 action（从 1 起，整轮拒绝为 0）、原因 reason、已知限制区域中心 conflict_m 和欠缺余量 shortfall_m。缺少区域证据或余量时对应字段填 null。可附所需余量 required_m、可用余量下界 available_m、缺测项 missing 和 failed_action [方向,x,y,挂车航向,铰接角]。space_change 汇报两轮之间新增和消失的占用框及未知区框数量，以本轮几何为准 |

`conflict_m` 在同一目标坐标系中标注净空不足样本所受限的占用框或未知区框中心。搜索失败时，坐标只描述其中一个被拒绝的样本。仅受已测边界限制或缺少限制框时填 null。

执行中的车组行驶后停车并拒绝剩余方案时，`previous.expected` 和 `previous.actual` 记录该次停车的预期与实测姿态，沿用上表格式。`previous.stop_error` 为实测减预期的 [纵向米数,横向米数,航向弧度,铰接角弧度]。纵向和横向以预期停车航向为轴，向前和向左为正，角差归一到 [−π,π)。该次停车可对应较早的动作，`action` 和 `failed_action` 仍指被拒动作。全程末段已停稳但游戏尚未认可时也可提供这三个停车字段，此时 `reason` 为 `NOT_RECOGNIZED`，动作为全程方案的末段。 修正路线超出纵向到达容差时，`reason` 为 `RECOGNITION_LIMIT`，`required_m` 和 `available_m` 分别表示路线行程和微调上限。车组起步前被拒时省略这三个停车字段。新方案从本轮观测的车组姿态开始。已有云端配置须在同意新增字段后更新 `DOCKPILOT_ASTRA_FIELDS`。

位姿为 [x,y,航向]，用米和弧度，逆时针为正。以货场中的目标挂车 SDK 参考点 T 为原点，目标航向 θ 为 +x，左侧为 +y。货场点 P 的局部坐标为 R(−θ)(P−T)，局部航向为 wrap(航向−θ)。回复中的局部停稳点 p 转回 T+R(θ)p，航向为 wrap(θ+局部航向)。R 是二维旋转。铰接角为 wrap(牵引车航向−挂车航向)，wrap 归一到 [−π,π)。画面角度不参与此变换。

## 回复和拒绝

只接收一个 JSON 对象，禁止重复字段、额外字段和控制指令。回显协议四个常量、view 和 target_id，给出 kind、非空 reason 和 evidence。只读停车类判断可省略 target_id，提供时必须一致。

- `full` 和 `stage` 必须给非空有序 actions。每项严格包含 direction（forward 或 reverse）、x_m、y_m、heading_rad 和 articulation_rad。位置取停稳时的挂车 SDK 参考点，航向为挂车航向。点须在货场内，航向在 ±π 内，铰接角绝对值小于车辆硬限。
- `full` 最后一站按挂车 SDK 参考点应用请求的本地 `arrival`，纵横向及航向误差不得超过各自上限，铰接角绝对值须小于最终上限。整份方案验证继续核对求解所得的挂车轴心和本地目标。`stage` 另需非空 improvement 和非空字符串数组 recheck。 [到达容差档案](world.md#档案格式)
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
