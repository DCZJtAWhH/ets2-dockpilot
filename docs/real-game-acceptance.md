# DockPilot 实机验收清单

**当前预览包保留手动驾驶。** [兼容清单](../calibration/catalog.txt)只有 `DP1` 标记，尚无经过实机验证的组合，正式自动入库会拒启。按[安装说明](install.md)验证启停和诊断。开发人员可按下文单独开启只读采样或空场演练。第 3、4 节仅供候选构建就绪后按[规格 #1](https://github.com/DCZJtAWhH/ets2-dockpilot/issues/1)和[产品需求](../ETS2-Parking-PRD.md)执行。

**职责**　玩家在场驾驶、接管、核对实际游戏表现。维护者负责标定、候选构建与测量。工具只做回放、导出和统计。独立复核员用同步画面、轨迹和原始日志审查每次尝试。随时准备人工制动，发出停车请求后无法确认停稳、输入异常或收到接管警报就立即接管并停止该项测试。

## 1　先验证启停与只读采样

- [ ] 首期按 [ADR 0012](adr/0012-lyon-tradeaux-steerable-trailer.md) 核对里昂 Tradeaux、沃尔沃 FH 2024 4×2 和末轴可转向三轴半挂车。固定 Windows 11 x64、Steam 单机 ETS2 具体构建、真实自动挡与键盘、语言、界面缩放、分辨率、光照及原生视角。玩家无需安装编译用 SCS SDK 1.17。记录游戏产品版本、Steam buildid 和模组版本。
- [ ] 确认六个轮位和转向标志均完整，只有索引 4、5 可转向。在具备动态轮角采集能力的开发构建中，手动复核直行、左右转弯、回正、倒车及停稳换向时的末轴响应。保留独立样本核验模型误差。旧录制 DPR9 只能复核静态配置和车组运动轨迹。
- [ ] 退出游戏，用 `Get-FileHash` 核对可信压缩包与制包时留存的 SHA-256，完整解压。以下命令都供现场人员在解压根目录用 Windows PowerShell 执行。通过 Steam「管理 → 浏览本地文件」取得含 `bin` 的根目录。单独运行第一行，若列出任何开发开关，请关闭这些开关并重开终端。

```powershell
Get-ChildItem Env:DOCKPILOT_*
$game = Read-Host '粘贴游戏根目录，不带引号'
(Get-Item -LiteralPath "$game\bin\win_x64\eurotrucks2.exe").VersionInfo.ProductVersion
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\setup.ps1 -Game $game -Action Install
```

- [ ] 按[安装说明](install.md)从 Steam 启动，允许 SDK。进入驾驶后查 `game.log.txt` 的 `STANDBY` 和唯一无窗口的 `dockpilot-core.exe`，确认无自动输入，退出游戏后后台消失。升级或产品版本变化时重新核验。
- [ ] **仅供开发采样。请事先征得玩家同意。** 完全退出游戏和 Steam，在未启用其他开关的独立终端设置开关，从该终端启动 Steam，再启动游戏。只看内存观测时将第一行换为 `$env:DOCKPILOT_OBSERVE='1'`。录制可能包含私人画面，限时保存在本机。每次更换模式都完全退出游戏和 Steam，再关闭该终端。

```powershell
$env:DOCKPILOT_RECORD = '1'
& (Get-ItemPropertyValue 'HKCU:\Software\Valve\Steam' -Name SteamExe)
```

- [ ] 玩家手动接真实任务、选停车难度、驶入货场并手动停靠。复制[现场记录空表](field-samples-template.csv)，按匿名样本记录多起点、目标编号与方向、相邻位、反向、遮挡、车辆突入、旧提示、普通摘挂、跳过选项、仅绿框及本次允许卸货或摘挂提示的出现与消失。按[采样说明](observation.md)分段。退出后，取文件名中的录制号，再从回放中选有 `frame_us` 的观测号。

```powershell
Get-ChildItem "$env:LOCALAPPDATA\DockPilot\recordings" -Filter *.dpr
$recording = Read-Host 'recording_id'
.\dockpilot-replay.exe replay $recording | Set-Content -Encoding UTF8 ".\observations-$recording.jsonl"
$observation = Read-Host 'observation_id'
.\dockpilot-replay.exe frame $recording $observation
```

**到此先复核。** 维护者须能在独立样本中区分当前目标、方向与本次停靠认可。按[画面](observation.md)和[货场](world.md)复核四点固定地面投影、车组尺寸、铰接边界、扫掠、占用与盲区。随车移动的视角、阴影或自车遮挡使识别失效时，保持只读。

## 2　空场低速演练

- [ ] **演练会移动车组。** 仅在无障碍平坦空场，单独按[空场演练](control.md)开启 `DOCKPILOT_TEST_DRIVE=1`。它不检查障碍。禁止同时开 `DOCKPILOT_PARKING`。保留人工键盘，先核对默认启动键 `[`、退出键 `]` 无冲突和全部驾驶、制动键覆盖，再核对三轴方向与回零、升降挡及驻车绑定。任何一项无法确认就不要启动。
- [ ] 分次验证制动交接时松开原有全部制动键前保持静止、再踩或其他驾驶操作及退出立即交权、停稳后经空挡换向、停稳驻车与清零。逐项测试低帧率、暂停、失焦、读档、后台中断与重启。失联应保护停车，撤权后不得自行继续。确认实际车辆反馈和键盘接管，不能仅凭制动请求或声音判定停车。
- [ ] 按行驶方向、速度、载重及帧率实测转向、制动延迟和最差停距。待档案格式支持末轴响应后，维护者再建立与首期车组匹配的[货场与车组档案](world.md)、画面模板、[控制参数](maneuver.md)和[车位缓存](precompute.md)。未核实的参数不得套用仿真值。

## 3　候选构建就绪后，先做一场真实闭环

**当前预览包无法执行此阶段。** [#20 离线记录与缺项](lyon-m6.md)。 维护者须先验证末轴模型、匹配、扫掠和失效保护，再把已核实的具体构建、车组与档案组合编入允许清单，按[清单说明](catalog.md)提供匹配档案和协议一致的插件与后台。当前制包及安装脚本拒绝非空清单。手填档案或开环境变量都无法放行。禁止部署测试替身或虚构构建。

- [ ] 按 [ADR 0014](adr/0014-model-led-parking.md) 验证未启用云端时无外发。启用前核对地址、脱敏范围及各轮字段。单独测试等待中接管、断网、停靠认可、同一尝试上一轮回复迟到和后台重启，确认不会误起步。
- [ ] 以尝试编号和轮次关联目标证据、命令所依据的观测、模型动作顺序和停稳目标、本地验证结果、拒绝原因、实际到达偏差和下一轮决策。记录模型、耗时和用量，避免保存原始画面或自由文本到常规日志。
- [ ] 分别核验一次规划到终点和停稳后分阶段重规划。正常换向无需新请求，阶段到达必须使用新画面和实测姿态。核对中间停车不会被算成成功，模型请求不会重置总时限，玩家无需逐段确认。仅完整真实任务计入成功。
- [ ] 按[单场流程](parking.md)在候选环境单独启用 `DOCKPILOT_PARKING=1`，验证视角与提示可见性。另测无任务、缺档、挂车断开、目标不唯一或已有认可均须拒启，无自动起步。玩家选好停车任务、驶到起点、挂车已连接并停稳后按一次启动键。只允许按提示松开原先持续按住的刹车。场内速度不得超过 5 km/h，末段不得超过 1 km/h。从请求到完成须小于 180 秒。
- [ ] 复核全程真实行驶、无干预无碰撞、同一目标、行驶后首次出现本次停靠认可且持续至停稳驻车、挂车仍连接。不得自动摘挂、卸货或跳过。单独测试占用、画面丢失、失联和接管。遇阻停车最多等待 15 秒，重新核实后提示实际显示满 3 秒并再次确认安全才可动，连续无进展最多 3 次。故障测试与调参样本单列。

## 4　冻结五场百次，分别核查成功率和性能

- [ ] 先按[报告格式](report.md)将 `plan.json`、判据、起点实测位姿及 `(Get-FileHash .\plan.json).Hash` 只读归档。五个原版平坦货场各 20 个新真实任务，覆盖左右倒车、窄位、不同起点、夹角、载荷及视角。只绑定每项首次请求，拒启、超时、接管均计失败，禁止重试替换。
- [ ] 使用默认日志，关闭开发录制。另经同意用独立同步画面、场地几何与轨迹复核轻微擦碰、任务唯一性和真实驾驶。[现场表](field-samples-template.csv)仅为人工笔记，编号列用文本，未知留空，`evidence_ref` 填本地证据索引。**不能直接传给报告工具。** 独立复核员按报告格式另写 `results.json`，填写冻结计划的 SHA-256、字符串 `run_id`、整数 `attempt_id` 和 JSON 布尔值。缺证不得认定无风险。
- [ ] [帧表副本](frames-template.csv)填好后另存 `frames.csv`，可直接传给 `-Measurements`。外部逐帧采集，UTF-8、逗号分隔、小数点。同组对照的前八列保持一致，均须匹配 `[A-Za-z0-9._-]{1,64}`。`mode` 分 `default` 和 `debug`，`phase` 分 `off`、`standby`、`parking`、`fault`。`frame_ms` 必须为正，其他未测留空。独立测制动生效、停距与低帧率接管延迟。

### 退出后按尝试留证

先保留原日志。每批在独立包目录只运行一次第一行，创建空 `exports`。后续每次导出使用实际游戏运行编号和入库尝试编号。禁止混入整场导出或观测回放。保留不同批次的原件，写入前确认同名文件不存在。每次运行诊断或报告工具后核对 `$LASTEXITCODE`，非零时停止并保留原始文件排查。

```powershell
New-Item -ItemType Directory -Path .\exports
Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory
$run = Read-Host 'run_id'
$attempt = Read-Host 'attempt_id'
.\dockpilot-diag.exe export $run $attempt | Set-Content -Encoding UTF8 ".\exports\$run-$attempt.jsonl"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\report.ps1 -Exports .\exports
```

冻结批次的 `exports` 目录仅放 100 份首次请求导出。在同一包根目录备齐两份 JSON 和帧表后，再运行完整报告。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\report.ps1 -Exports .\exports -Plan .\plan.json -Results .\results.json -Measurements .\frames.csv | Set-Content -Encoding UTF8 .\report.json
```

- [ ] 查 `first_anomaly`、`final_reason`、`gaps` 和 `unknown`。若停车请求记录了 `first_acceptance_us`，须与首次认可观测的 `captured_us` 一致且晚于 `input.motion`。出现 `invalid_first_acceptance` 或时刻冲突时按未知处理。总计至少成功 95/100 次，且每场至少成功 18/20 次，成功样本额外驾驶、点击车位、中途确认均为零。**任何碰撞、误锁、虚报、撤权后自启或旧输入无法可靠终止都阻断发布。**
- [ ] 使用默认日志时，待命和入库平均帧率相对关闭模组时的降幅均不得超过 5%。缺配对数据时 `fps_target` 为空。另查故障高峰、规划和端到端高分位延迟、最差停距及低帧率接管。当前视觉约 34 ms 一轮，20 ms 管道轮询不能证明已达到 50 Hz 控制目标。`trial.threshold_met` 只做统计，所有缺证或未达项须另列，不能据此批准发布。
