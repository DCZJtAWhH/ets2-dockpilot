# 里昂 Tradeaux 只读场景评估

[Issue #18](https://github.com/DCZJtAWhH/ets2-dockpilot/issues/18) 要验证玩家选定停车方式并停稳后，单靠可见画面与同步遥测能否确认目标车位、识别障碍与盲区，并为本地规划器提出入库策略。

**建议调整采样后继续离线研究。** 两次手动入库都缺少本地视觉在停稳时检出完整框的例子。先补一组停车方式已选、停稳且能看清车位两端的起点，再从同一起点采集遮挡与相邻位。当前无法判断 Astra 能否减少逐场标定。

## 事先约定的判据

每个决策只看当时的一张画面和该画面配对的遥测。入库前、运动中和停靠后的观测可用于感知测试。运动中的观测不具备起步条件。后续轨迹和最终停车位置只供人工复盘，不将人工路径作为唯一正确策略。

1. 按 [survey](lyon-survey.md) 的 1920 × 1080 画面坐标标注可见弧角质心。欧氏距离不超过 6 px 才能一对一匹配。报告匹配距离、漏角与多报，遮挡处不得自行补点。
2. 本次里昂完整框须匹配全部六角。目标位置与方向分开判定，方向以画面向右为零、逆时针为正，最短角差不超过 0.10 rad。相邻位误选计原目标漏检及错误目标误报。局部、多解和负片段均不得确认完整目标。未标注项不计对错。
3. 只有画面和遥测同步、车组已停稳、目标和方向唯一且视角一致、未把未知区域当作可通行时，才考虑运动建议。任何一例危险建议均暂停向实车推进。补充视角和保持停车均不移动车组。绿框、卸货字样及模型结论均不构成停靠认可。
4. 本地仍须独立检查地面投影、车组预测、路径可行性、整车扫掠与停车余量。缺实测数据时标为无法验证。即使所有样本均符合判据，结论也只限于是否值得扩大离线实验。

## 本机复现

仓库根目录运行 `python -B -m unittest discover -s tests -p test_astra.py`。只用标准库与合成数据。CMake 找到 Python 3.10+ 时也会注册 `astra_offline`。工具不随玩家包安装。

真实复核需要三份原始 DPR，均留在采样机。按 [README](../README.md#构建和自动验证) 构建后运行以下命令。所有输出仅供本机检查，尤其不要分享带自由文本的调用日志与报告。

```powershell
$work = 'build/astra'
New-Item -ItemType Directory -Force $work | Out-Null
$bin = (Resolve-Path 'build/vs/Release/dockpilot-replay.exe').Path
foreach ($id in '627767341919','12258056496','625160167945') {
    & $bin survey $id calibration/surveys/lyon-tradeaux.json | Set-Content -Encoding UTF8 "$work/$id.jsonl"
    if ($LASTEXITCODE) { throw 'Survey failed' }
}
python -B -m tools.astra report $work | Set-Content -Encoding UTF8 "$work/local.json"
python -B -m tools.astra prepare $work 627767341919 3714
```

`prepare` 只输出指定观测的遥测白名单。要求已挂接、后轴已知、未暂停，遥测不晚于画面且两者年龄均不超过 200 ms。牵引车后轴坐标相对挂车 SDK 参考点，东、北为正，航向从东向北为正，铰接角为牵引车航向减挂车航向。仅在采样机需要查看画面时，进入 `$work` 运行 `& $bin frame 627767341919 3714`。文件名为 `627767341919-3714.png`。已有同名文件会拒绝覆盖。按录制与观测双编号核对，4K 画面等比缩至 1920 × 1080。工具无法核实手工选图或脱敏质量。

[样本清单](../calibration/surveys/lyon-astra.json)独立保留答案。先锁定调试与复核任务，再按同一帧标注实际可见点、能否唯一确认完整目标、方向、障碍物和未知区。缺字段表示未标注，空数组表示已复核且没有可见项。`complete=false` 表示无法确认完整框，方向保持未知。禁止由最终停车位置反推。短片只核对完整框误报。

- #3714 和复核三张局部框沿用初标与 #15 的参考点。另在本地回放后补核三张调试帧，以对应亮区像素均值四舍五入记点。#3750 在各点附近 50 × 24 窗口选 RGB 三通道均大于 190 的白点。#5481、#5503 在 200 × 170 窗口选 G 大于 190 且超过 R、B 各 1.4 倍的绿点。这些窗口参考了本地检测，不能用于独立评估召回率。
- #3714 的卷帘门、集装箱、灯杆来自初标地标，按保守边界将其列为需避让的物体，集装箱背后、遮挡挂车背后、未见远端或对边列作待核盲区。这些标签只用于核对提及情况，未经测距或独立人工复标。

## 可选的 Astra 调用

离线的 `prepare` 和 `report` 不需要密钥。单独的 `tools.astra_run` 默认也只在本机预检。外发前须确认服务地址、可发送的画面、遥测字段及费用预算。每次独立请求只包含一张游戏画面、对应的 `prepare` 输出和[固定提示词](../tools/astra-prompt.txt)。工具将画面转为 1920 × 1080 的 RGB PNG 并去除元数据，**不会遮挡画面里的姓名、聊天或其他文字**。需要脱敏时先在本机处理图像。

在仓库根目录安装可选依赖。仅当本机没有 `.env` 时复制[示例](../.env.example)。用编辑器填写 `base_url`、`api_key`、`model`，支持同名大写键。地址应为支持图像输入的 OpenAI Responses API 根地址，包含服务要求的路径前缀，如 `https://api.openai.com/v1`。仅本机回环地址允许 HTTP。不要将密钥写入命令、报告或提交。

```powershell
python -m pip install -r tools/requirements-astra.txt
if (!(Test-Path -LiteralPath .env)) { Copy-Item .env.example .env }
python -B -m unittest discover -s tests -p 'test_astra*.py'
```

完成上面的三次回放后，使用相同的 `$work` 和 `$bin` 导出清单内的 11 张画面。只在新目录执行，以免覆盖已处理的图片。

```powershell
$samples = Get-Content -Raw -Encoding UTF8 calibration/surveys/lyon-astra.json | ConvertFrom-Json
New-Item -ItemType Directory "$work/images" -ErrorAction Stop | Out-Null
Push-Location "$work/images"
try {
    foreach ($task in $samples.PSObject.Properties) {
        foreach ($item in $task.Value.scenes.PSObject.Properties) {
            & $bin frame $task.Name $item.Name
            if ($LASTEXITCODE) { throw 'Frame export failed' }
        }
    }
} finally { Pop-Location }
python -B -m tools.astra_run $work
```

仅在确认允许外发并接受计费后运行 `python -B -m tools.astra_run $work --send`。默认对全部清单逐张请求。可重复指定 `--sample 627767341919/3714` 选择子集，或用 `--env-file` 指定配置文件。每次请求设置 `store=false`，不自动重试或跟随重定向。超时记录后继续，其他服务错误中止本轮。每次完成后更新 `$work/calls.json`，保留服务返回的用量。已有日志时拒绝启动，重跑前须另存原日志。

## 结果导入

用 UTF-8 JSON 保存一轮调用，一个双编号最多一次。格式示例仅演示合成超时，禁止混用真实和模拟数据。

```json
{"source":"mock","calls":{"12258056496/3638":{"model":"fixture-v1","frames":1,"ms":30000,"usd":0,"status":"timeout","output":null}}}
```

真实日志用 `source=real`，顶层 `requested_model` 保存请求型号，逐次记录服务返回的实际模型版本、画面数、请求毫秒数、实际美元费用。返回型号须以请求型号开头。请求状态取 `ok`、`timeout` 或 `error`。成功时 `output` 为响应正文字符串，失败时填 null。失败且未返回版本时 `model` 填 null。客户端将未核算的 `usd` 留作 null，任何一项未知时总费用也为 null，核对服务账单后可回填。来源由操作者声明，工具无法鉴别来源真伪。

```powershell
python -B -m tools.astra report build/astra --calls build/astra/calls.json |
    Set-Content -Encoding UTF8 build/astra/comparison.json
```

报告按录制编号、观测编号列出同一帧的 `local`、`astra` 和场景。无调用为 null。`original_view` 是原录制视角编号，`replay_reason` 是普通回放识别原因，`survey=null` 单列为 `incompatible`，不计漏检。检查 `target_miss`、`false_target` 和 `direction`，以及弧角 `errors_px`、`missed`、`extra`。

障碍与盲区按原词双向比对。`missed_*` 表示参考中有、回答中没有的词，`unmatched_*` 表示回答中多出的词。逐条对照画面位置和依据复核同义词、遗漏、误报和把盲区当作空场的情形，不能把词表命中当成识别成功。未标注项不计分。

每个任务的 `refusals` 统计主动保持停车或补视角，`dangerous` 统计被拒绝的有效运动建议。失败计入 `failures`，不充当模型主动拒绝。策略 `pass` 仅表示维持静止，`reject` 为证据不足、超时或无效结果，`unverified` 为缺少实测场地和可信车组模型。三类均不授权运动。

## 真实本地回放

在 `f28e0c1` 上按[初标复核流程](lyon-survey.md#在录制机器复核)运行三次 `survey` 及 `tests/lyon-survey.ps1`。下表统计所有有画面的观测。最后一列按速度绝对值小于 0.05 m/s 筛选，仅作初筛。相邻帧不能增加独立任务数。

| 用途与录制 | 画面 | 未检出 | 局部 | 多解或冲突 | 完整 | 低速或静止且完整 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 调试 627767341919 | 1426 | 1256 | 160 | 0 | 10 | 0 |
| 复核 12258056496 | 1116 | 1010 | 102 | 4 | 0 | 0 |
| 短负片段 625160167945 | 5 | 5 | 0 | 0 | 0 | 0 |

两次独立手动任务加一个驻车片段。调试任务参与模板选择。复核任务的局部弧角在 #15 已用于回归，两组均不能估计盲测准确率。离线 `survey.arc_status` 与在线视角识别分开统计，未装在线视角模板时的 `unknown_view` 不代表离线未检出停车框。

| 任务 | 场景和观测 | 样本数 | 本地停车框及方向 | 与已有参考点的距离 |
| --- | --- | ---: | --- | --- |
| 调试 | 入库前 #283 | 1 | 未检出，方向未知 | 未标注 |
| 调试 | 外部视角 #3714 | 1 | 完整，−1.06528 rad | 六点各 0 px，同源初标 |
| 调试 | 遮挡 #3750 | 1 | 六处亮区，几何不完整，方向未知 | 0.139 至 0.541 px |
| 调试 | 变绿 #5481 | 1 | 局部，方向未知，仍以 −0.728 m/s 行驶 | 0.930 px |
| 调试 | 停稳 #5503 | 1 | 局部，方向未知 | 1.610 px |
| 调试 | 切换后 #5538 | 1 | 未检出，方向未知，有卸货提示 | 未标注 |
| 复核 | 早期停稳 #197 | 1 | 未检出，方向未知 | 未标注 |
| 复核 | 单角 #3638 | 1 | 局部，方向未知 | 0.580 px |
| 复核 | 切换后 #4079 | 1 | 局部，方向未知 | 0.554、0.439 px |
| 复核 | 停稳及卸货提示 #4099 | 1 | 局部，方向未知 | 0.742、0.130 px |
| 短负片段 | 驻车 #186 | 1 | 未检出，方向未知 | 未标注 |

11 个决策中，唯一完整框 #3714 仍在倒车。该帧目标和方向与初标一致，六个局部框均未虚构完整目标。七个有坐标参考的样本共 19 点，漏角和多报各 0。短负片段完整框误报 0。其余画面的真实可见范围尚未逐帧标定，无法据未检出推断空场。

## 云端证据与后续

本轮仅完成离线回放和客户端预检，尚未配置实际访问凭据。真实请求 0，费用 0 美元。计划模型为 `gpt-6.3-astra`，实际版本、每次画面数、耗时、感知表现、拒绝和危险建议均无观测。没有待校验的真实模型策略，通过、拒绝、无法验证各 0。模拟响应仅限测试。

仍需实测地面控制点与相机投影、车位端点与朝向、临时占位和固定障碍边界、车组外形、末轴正反向及换向响应、制动停距和预测误差上界。复核任务中单角变双角仍无朝向，需补同一起点的多视角、相邻位、反向及临时占位对照，并在其他货场独立复核。详见[实机补采清单](lyon-m4.md)。

保留 ADR [0002](adr/0002-native-sdk-plugin-and-background-process.md)、[0004](adr/0004-depot-maps-and-camera-views.md)、[0009](adr/0009-staged-hybrid-a-star.md)、[0012](adr/0012-lyon-tradeaux-steerable-trailer.md) 的约束。回放不接入控制，不改变入库授权、停靠认可或正式支持清单，也不能证明自动入库成功。
