# 离线诊断与发布验收

当前开发预览没有通过实机验收。工具只检查提供的数据、计数和门槛，不批准发布。所有输入留在本机。请在空目录中分别归档各批次，使用脱敏编号，不填玩家姓名、账号、完整路径、存档内容或原始画面。

## 诊断汇总

在已解压的预览包根目录用 Windows PowerShell 运行。把示例中的游戏运行编号和入库尝试编号换成实际值。退出游戏后按尝试分别导出，每份文件只包含一次尝试。不要使用整次游戏运行的导出。

```powershell
New-Item -ItemType Directory -Path .\exports
.\dockpilot-diag.exe export 123 42 |
    Set-Content -Encoding UTF8 .\exports\123-42.jsonl
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\report.ps1 -Exports .\exports
```

报告输出 JSON。相同文件按内容去重，同一编号的不同导出报错。导出格式错误或末行损坏时请从原日志重新导出，缺失的原始记录会在导出摘要中留下缺口。按游戏构建、模组版本、货场、车组、标定版本、是否调试录制分组，未记录的维度或分布为 `null`。同一组的分母包括拒启、超时、玩家接管和结果未知的入库尝试。失败按最终原因统计。超时包括 EXPIRED 与以 _TIMEOUT 结尾的原因。接管请求、玩家接管各按发生过该事件的尝试数统计。缺口是各次导出报告值之和，同一游戏运行的公共缺口可能重复。

耗时从启动请求到终态。分布列出样本数、最近秩 P50、P95、P99 和最大值。每个规划编号只取一次耗时，重规划次数为首次规划后的规划数。重试记录每次尝试最高连续无进展计数。视觉计算耗时按已记录帧统计。控制请求至提交按后台进程、授权和指令编号匹配，只统计首次提交。游戏实际制动生效延迟需独立测量。

判定完成需要授权前已有目标车位证据，授权后至结束的每条观测都必须能核对同一任务、标定版本和目标车位。停靠认可须在授权后出现并持续到驻车，后台和插件都要确认挂接、停稳及驻车。认可标志和提示内容矛盾，或缺少上述证据时，即使插件报告完成，也按未知处理。

## 四阶段性能对照

附加 `-Measurements .\frames.csv`，每帧一行，UTF-8 逗号分隔，十进制小数点。固定同一构建、模组版本、货场、车组、存档、视角和起点，每个组合分别采集关闭模组 off、待命 standby、执行入库 parking、故障高峰 fault。关闭时也标注该轮对照的模组版本和模式。默认日志 default 与显式调试 debug 分开归档。

```csv
game_build,mod_version,depot_id,rig_id,save,view,start,mode,phase,frame_ms,cpu_pct,gpu_pct,memory_mib,brake_latency_ms,stopping_m,takeover_ms
```

帧时间必须为正。用相同外部采集方式测量总 CPU、GPU 利用率和内存占用。按同步画面和车辆反馈复核观测至制动生效的延迟、实际停车距离及低帧率主动接管到自动输入清空的延迟，仅在对应帧填写，未测留空。帧率为 1000 除以平均帧时间。默认日志的待命和执行相对关闭的平均帧率降幅都不超过 5% 才满足 `fps_target`，缺少配对数据时为 `null`。另查故障高峰、最差停距、高分位延迟和低帧率安全响应。

## 独立真实任务

先完成单场实机闭环。另建目录，只放冻结批次的一百份尝试导出，附加 `-Plan .\plan.json -Results .\results.json`。两个文件采用 UTF-8 JSON。以下是字段示例，只列一项，不能作为实测数据使用。

```json
{"game_build":"1.62.4.2","mod_version":"0.1.0","criteria":"review-v1","samples":[
  {"job":"trial001","depot_id":1,"rig_id":77,"world_version":5,"start":"pose01","angle_rad":0.2,"cargo_kg":8000,"view":1,"side":"left","narrow":false}
]}
```

正式验收前将计划、判据、起点编号对应的实测位姿和计划文件 SHA-256 一并只读归档。仅限核实过的 1.62.x 构建，示例版本仅示意字段格式。五个原版平坦货场各 20 个新任务，覆盖 left、right 和狭窄月台。不得复用调参样本。job 是冻结清单内唯一的匿名编号。每项只绑定首次请求，不能以稍后的成功重试替换失败。同一运行、同一插件实例内重复出现的任务编号会阻断验收。跨运行、重载和缺少任务编号的情况仍需人工核对。计划摘要可用 `(Get-FileHash .\plan.json).Hash` 获取，另与归档核对。

```json
{"plan_sha256":"replace-with-frozen-digest","samples":[
  {"job":"trial001","run_id":"123","attempt_id":42,"new_real_task":true,"reviewed":true,"extra_actions":0,
   "collision":false,"wrong_target":false,"false_success":false,"resumed_after_revoke":false,"stale_input":false}
]}
```

独立复核员按原始证据确认真实新任务、原版平坦货场、对应冻结起点和任务、实际驾驶轨迹、目标、停靠认可、挂接、停车与驻车，验证未跳过或使用非驾驶方式，才填写 reviewed。extra_actions 合计额外驾驶操作、点选车位和中途确认，成功样本必须为零。任意碰撞、锁错目标、虚报成功、撤权后自行恢复或无法可靠终止旧输入均阻断。证据不足不得填写无风险。工具无法认证人工声明或发现被外部替换的原始证据。

`trial.threshold_met` 只接收默认日志完整的样本，排除虚构宿主构建。它检查这批样本的记录、复核和成功数，至少 95/100 且每场至少 18/20。缺少计划和复核时 `trial` 为 `null`。另行检查性能对照和全部安全证据，结果不得用作自动授权或发布开关。

对失败样本保留脱敏导出及首次异常，按相同条件补录新回归场景。优先回归占用突入、低帧率接管、画面中断、停靠提示丢失与后台失联。仅显式开启开发录制后可进行离线回放。回放用于复核观测，跟踪与制动效果另用响应指令的闭环仿真及实机核对。
