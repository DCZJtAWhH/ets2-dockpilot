# M4 开发者自动标定

仅供单机、玩家在场、独立测试档。使用 [ADR 0012](adr/0012-lyon-tradeaux-steerable-trailer.md) 的里昂车组。默认关闭。工具留在源码树，按 [README](../README.md) 构建并安装同一版预览包。DLL 和后台使用协议 v11，继续读写 DPRA/B/C，旧格式缺少的轮角保持未知。仅在本地处理。正式入库、M3 演练和本模式互斥。任何候选值都不会写入驾驶档案。

## 单独核对输入设备

不需要启动演练。退出 ETS2 和 Steam，确认没有准备中的试验或其他驾驶开关。在独立 PowerShell 中运行以下命令，从该 Steam 启动游戏。在标题画面的设置中核对设备，避免点击按键分配框。

```powershell
$env:DOCKPILOT_INPUT_CHECK = '1'
& (Get-ItemPropertyValue 'HKCU:\Software\Valve\Steam' -Name SteamExe)
```

此模式与演练、正式入库及 trial.txt 互斥。设备只提供三条零值轴和三个释放状态的按钮，不读取启动键。game.log.txt 的 `INPUT_CHECK registered` 表示注册成功，`six neutral inputs polled` 表示引擎已轮询完整一组六路输入。无法由此确定游戏合并其他设备后的轴值、换挡响应或人工接管。检查后退出游戏和 Steam，关闭该终端。

退出前后各用下方的 `$p` 运行一次 `& ./tools/trial.ps1 Bindings @p`。它按手动存档时间找到所属档案，只读核对六项设备映射，不要求已读档或已启动游戏。若升降挡显示「复杂控制」，不要尝试点击展开。游戏退出时仍可能回写按键。出现 `UNVERIFIED_BINDINGS up` 时检查升挡是否失去设备按钮，并复核鼠标视角键。

## 启动、读档与只读采集

在仓库根目录运行 Windows PowerShell。先在游戏中准备独立手动存档，记下本地时间和名称，核实 Steam 已登录。示例中的路径按本机替换。工具只看手动槽位 info.sii 的修改时间和游戏日志的最后一次读档路径。时间不唯一、同步改变时间、Steam 冲突或账号提示时停止，交给玩家确认。不要修改或覆盖原档。

```powershell
$p = @{
  Game = 'D:\Steam\steamapps\common\Euro Truck Simulator 2'
  Profiles = 'D:\Steam\userdata\<当前账号>\227300\remote\profiles'
  Saved = '2026-12-20 13:53:35'
}
& ./tools/trial.ps1 Start @p
```

Start 检查本机 DLL、后台、OpenCV 与构建目录的哈希及至少 2 GiB 可用空间。未启动时向 Steam 请求启动，已启动时检查同一路径的后台。等待游戏 SDK 确认，进入“加载游戏”，隐藏自动存档。也可从已读入的测试档开始。

在 3840×2160 中文界面可用本机核验过的整窗 PNG 作为模板。记录模板里目标的行号，包含名称、保存时间和加载按钮，光标移出列表。标题菜单和游戏内重载各用自己的模板。省略 `-Load` 只检查，附加 `-Image` 始终离线。只在前台识别到唯一可见项、悬停后复核通过才双击。未识别、重复、动效、缩放或鼠标灵敏度不符均可能拒绝。不要在操作期间移动鼠标。工具不会确认进度丢失对话框或输入授权键。

```powershell
& ./tools/trial-load.ps1 -Reference ./build/vs/list.png -Row 4 -Load
# 读档完成后，核对槽位，再开启本次游戏的录制
& ./tools/trial.ps1 Verify @p
& ./tools/trial.ps1 Capture @p
# 回到驾驶位，有新鲜遥测后检查
& ./tools/trial.ps1 Standby @p
```

Capture 只启用本次运行的只读采集，约一秒后生效。菜单或暂停时预检会报告 STALE_TELEMETRY。索引 4、5 每帧检查订阅、有效位、圈数转弧度和双轮符号，左正右负。真实零值保留，缺失为 null。缺测允许玩家手动采样，禁止据此认定锁轴。诊断和录制保存在 %LOCALAPPDATA%\DockPilot 下。退出采集用 `& ./tools/trial.ps1 Stop`，再次启用要重新核实存档。

## 单次入库验证

先验证当前车组和载荷。多载重、多速度的完整标定和异常恢复实机复测后置。首轮仍须核实低速行车制动停距、场地边界和整车扫掠余量。倒车的末轴双轮角随行驶录制，停稳换向后按方向复核。游戏确认入库后收油制动，连续停稳再拉手刹，核对驻车反馈和输入释放。

真实自动挡踩住行车制动时，发动机挡位 `gear` 可能为 0。用 `displayed_gear` 核实仪表选挡。停稳且发动机处于空挡时，插件先核实满制动和连续两次目标方向的仪表反馈，再允许最多 0.15 的归一化油门请求。发动机在 2 秒内仍未接合时中止。行驶后按发动机挡位和有符号车速复核方向。旧录制的仪表挡位显示为 `null`。

## 受控组

**当前里昂实测地点未核实为空场，禁止直接用下述流程启动运动。** 玩家须独立测定平坦空场、保守限速、铰接角限值、全车扫掠范围和最差停车余量。保持场地封闭，随时接管。没有在线障碍物检测。禁止用本组待测极限、主动制造突入、碰撞或接近折叠来证明安全。先依照 [M3](control.md) 在独立配置验证真实自动挡、六项设备映射、物理接管与回零。关闭 M3 和正式入库后再准备本组。脚本只做键位文本初筛，实际映射必须由玩家验证。

每组一份 ASCII 文件，单行以空格分隔。所有字段必填，未确认的限值没有默认值。

```text
M4 批次号 试验号 起点号 kg X Z heading radius reserve speed steering articulation fps first review
```

- 三个编号用正整数。kg 为本次实测质量，X、Z、heading 为起点牵引车 SDK 参考点的米和圈数，来自 replay 的 truck_sdk。须在 0.1 m、0.002 圈以内复位。
- radius 为已经扣除整车外形和扫掠包络后参考点可活动的半径，最多 20 m。reserve 为另留的独立停车余量，包含反应、指令过期和误差。两者均为米。必须覆盖全过程，否则保持只读。
- speed 为蠕行目标 0.1 至 0.6 m/s，超过目标 0.15 m/s 触发保护。steering 为归一化转向幅度，大于 0.05 且不超过 0.25。起步时方向盘偏离中位不得超过 0.05，运动中实测转向也受本组幅度限制。articulation 为严格上限，最多 0.35 rad。这些软件上限不构成车辆安全证明。
- fps 为计划帧率 15 至 240，由玩家在游戏设置并核对。first 为 1 或 -1，指定先前进或先倒车。review 为 0 初标或 1 独立复核。每方向依次蠕行直行、左转、回正、右转、回正、收油后独立行车制动。各段上限 6 秒、1 m。首段要求稳定 800 ms，后续运动段 400 ms。换向前两次新采样确认停稳，再核对挡位和轮角。

```powershell
# 游戏退出后，仅在已核实测试条件时
& ./tools/trial.ps1 Prepare @p -Plan ./build/vs/group.txt -Confirmed
& ./tools/trial.ps1 Start @p
# 五分钟内启动，读档，回到驾驶位。可从第二台显示器或延迟执行检查
& ./tools/trial.ps1 Standby @p -Confirmed
```

Prepare 只准备本组，Standby 核对当前后台的预检时刻和观测文件头（DPRA 或 DPRC，遥测步长 744 字节）。每次 Standby 都先撤销旧确认，受控组加 `-Confirmed` 时再核对当前配置文件里的六项映射。确认绑定运行、后台实例、批次、试验、遥测周期和任务。重启后台或重载后必须重新核对。**仅玩家在游戏内按下启动键 `[` 才授权一次**。支持先按住行车制动，看到交接提示后松开。退出键 `]`、转向、油门、换挡、驻车或重新制动均交还控制。失焦、暂停、读档、遥测或轮角丢失、超限、后台或录制故障时停止续发运动。能控制时制动，看到 TAKE OVER NOW 立即接管并手动确认停稳与驻车。Stop 清理准备文件，不能代替紧急退出。启用受控组的游戏应退出后再正常启动以卸载设备。

重复时核对停稳、驻车和输入释放，通过系统菜单再次加载同一独立测试档，确认丢弃本次试验进度。复核起点和空场，重新 Standby 和手动授权。更换组时退出游戏、Stop，再 Prepare。不得自动续驶。

## 复核与补采

```powershell
$bin = './build/vs/Release'
& "$bin/dockpilot-diag.exe" export $run | Set-Content ./build/vs/trace.jsonl -Encoding UTF8
& ./tools/trial-report.ps1 -Bin $bin -Batch 7 -Run $run -Source measured |
    Set-Content ./build/vs/result.json -Encoding UTF8
```

受控组以 trial.recording 关联批次、试验、起点、运行、尝试和 DPRB。以 command_id、captured_us 对齐 control.request、input.applied、input.feedback 和 calibrate 的 observation_id。画面另由 observation 的 recording_id 和 frame_us 定位。每次授权独立录制。中断、日志缺口或未确认驻车和释放的组保留在 pending。按原计划从缺项重新开始。steering_response 列出前进和倒车每次转向与回正的指令、反馈、左右轮角和铰接角。steering_settle_us 从实际提交的首条指令的请求时刻算到同一目标下转向反馈首次进入 ±0.05。若目标改变前没有响应，延迟为 null。axle_delay_us 单独衡量从同一请求到左右末轴轮角较请求帧均同向变化至少 0.001 rad 的时间，保留该帧的左右轮角和铰接角。只在本段同向行驶且采样连续时取值。这个阈值用于离线筛选，延迟包含车辆运动与采样间隔，不能单独归因于转向机构。min_creep_mps 要求同向无制动至少 400 ms，相对段首速度变化不超过 0.01 m/s，相邻采样间隔不超过 150 ms。峰值与蠕行候选仅用于复核，不能当作安全极限。stop_rejected 记录污染或断档，末尾未停稳会另输出一条只有起点和原因的记录。原始观测、模型角点误差和制动积分方法见[里昂补采清单](lyon-m4.md)。

只读录制可用 Items 手工指定来源、初标或复核。同时传入运行编号时，按 trial.preflight 找到只读录制所属的运行。缺少 recording 的起点或载重会进入 pending。实测用 measured，合成用 synthetic，未指定为 unknown。独立复核使用另一起点和冻结的 model 文件。同组重复输入相同录制会拒绝。

```powershell
$items = @(
  [ordered]@{test=1;start=1;recording='602783071482';source='measured';role='fit';views=@(1)}
  [ordered]@{test=2;start=1;recording='603017961729';source='measured';role='fit'}
  [ordered]@{test=3;start=2;kg=5428.5;role='review'}
)
& ./tools/trial-report.ps1 -Bin $bin -Batch 1 -Run '134428369648424317' -Items $items |
    Set-Content ./build/vs/stationary.json -Encoding UTF8
```

停稳后由玩家切换已验证的原生视角，逐个保持，结束后自行恢复。通过 views 指定计划，annotations 关联地面参照、相邻位、遮挡、临时占位和未知区域。用 [现场记录表](field-samples-template.csv) 人工标注。具备地面标尺、车身测量及独立参照后给条目增加 yard 候选目录，调用 yard，从识别为完整停车框的静止画面选择观测。未匹配视角列在 missing。选中画面不代表可通行。原图与标注留在本机。

## 实机记录

2026-12-27，ETS2 1.62.4.2，运行 `134428435374832560` 在标题菜单确认「键盘 + DockPilot」、真实自动挡和驻车键。引擎轮询了六路中性输入，未读档。正常退出后六项文件映射仍通过，上下挡的实际响应待验。

2026-12-27，ETS2 1.62.4.2，3840×2160，里昂 Tradeaux，5428.5 kg。Steam 启动，按用户指定“停车”（2026-12-20 13:53:35）加载和重载槽位 6，运行 `134428369648424317`。启动菜单及重载菜单分别核对画面，进度提示由操作者确认。两次静止采集均未授权。正常退出后诊断导出 gaps=0，已恢复原插件。此轮实机使用开发中间版本，随后增加的运行与后台实例绑定、待命文件头检查及末次停稳写入确认仅通过模拟宿主或工具测试。

| 录制 | 周期 / 任务 | 双轮有效采样 | 按时刻匹配诊断 | 左 / 右首值 rad |
| --- | --- | ---: | ---: | --- |
| 602783071482 | 2 / 1 | 782 | 36 / 36 | −0.028748991 / −0.028198078 |
| 603017961729 | 5 / 2 | 600 | 20 / 20 | −0.028778613 / −0.028226666 |

表中 56 条带双轮角的预检记录均按采集时刻对齐回放，左右轮角、有效掩码和挡位一致。其中每次各一条已标记 STALE_TELEMETRY，仅用于检查记录一致性。两次订阅掩码均为 4095，有效掩码 63，最大绝对速度低于 0.005 m/s。两次均处于空挡，驻车反馈为关。

没有独立空场边界、停车余量或已验证的实机输入映射。授权运动、自动驻车和释放、前进与倒车的动态轮角、回正、换向、分载重停距、地面标尺和预测误差均未通过实机验收。只读结果不能证明锁轴或放行正式驾驶。
