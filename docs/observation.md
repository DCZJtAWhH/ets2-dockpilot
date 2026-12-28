# M2 手动停车观测

手动观测保持只读，采样前请关闭[空场演练](control.md)的 `DOCKPILOT_TEST_DRIVE` 开关。[里昂 Tradeaux 离线初标](lyon-survey.md)记录了实机停车框样式与卸货提示。下文的在线识别器仍以合成画面测试，视角、捕获延迟、帧率及识别效果需独立验证。代码不切换视角，不触发摘挂或卸货。停靠认可只是一条观测，不能据此推断自动入库成功。

## 诊断挂车轮轴遥测

挂车已连接但回放中的轮数和轴心为空时，可用 [AxleProbe](../tools/axle-probe.cpp) 检查 SDK 静态配置。`available=511` 只表示九个动态通道都有值。诊断插件单独监听配置事件，只向游戏日志写入几何数据和字段状态，不注册驾驶输入。它仅在 `BUILD_TESTING=ON` 时构建，预览包不含该 DLL。

按 [README](../README.md#构建和自动验证) 配置构建目录后，运行模拟测试。每行将探针读到的配置与正式采样器对同一事件的处理结果并列输出。

```powershell
cmake --build build/vs --config Release --target axle_probe_test
ctest --test-dir build/vs -C Release -R '^axle_probe$' -V
```

1. 退出 ETS2，仅将 `build\vs\Release\axle-probe.dll` 复制到游戏的 `bin\win_x64\plugins`，保留原有 `dockpilot.dll`。
2. 启动游戏，允许 SDK，载入已连接挂车的存档。无需驾驶或开启录制。在文档目录的 `Euro Truck Simulator 2\game.log.txt` 搜索 `AxleProbe`。按序号分别查看 `trailer` 和 `trailer.0`，载入完成前可能先出现 `empty`。
3. 退出游戏后移除 `axle-probe.dll`。重新启动前保存需要复核的日志行。

ETS2 1.62.4.2s 实机样例，见 [#12](https://github.com/DCZJtAWhH/ets2-dockpilot/issues/12)。

```text
AxleProbe #4 trailer.0 result=steerable count=6 hookZ=-5.06578 expected=0x3F positions=0x3F steerKnown=0x3F steerTrue=0x30 badType=0 badIndex=0 meanZ=3.00731 span=8.07309
```

位掩码从低位起对应从零编号的车轮。`positions` 和 `steerKnown` 均与 `expected` 相同，说明六个轮位和转向标志齐全。`steerTrue=0x30` 表示索引 4、5 可转向，触发了当前采样器的固定轴限制。若出现 `missing_steer`，应检查缺少哪些转向标志，不能把未知视为固定轴。`badType` 和 `badIndex` 统计类型不符及超出探针容量的轮索引。

`?` 表示未知。`meanZ` 是各轮局部 Z 坐标均值，`span` 是该均值减去连接点 `hookZ`，单位均为米。这些数值仅供诊断，不可直接用作可转向挂车的等效轴心或控制参数。即使 `result=ok` 也不代表取得入库授权。

### 核对后台、诊断导出和回放

按下节开启录制并载入同类挂车。退出游戏后，按 `recording_id` 和 `observation_id` 对齐后台日志中 `observation.data`、诊断导出和回放。以上例为准，逐项核对下表。SDK 浮点数的末位可能有舍入差异。

| 观测字段 | 示例及含义 |
| --- | --- |
| `trailer_config_source` | 最后收到的 `trailer` 或 `trailer.0`。每条配置完整替换上一条，重复不累加，缺项不从另一条补齐。 |
| `trailer_wheels`、`trailer_position_mask`、`trailer_positions_m` | 轮数 6，位置掩码 63，逐轮记录索引和局部 x、y、z，最多 12 轮。 |
| `trailer_steer_known_mask`、`trailer_steerable_mask` | 63 和 48。只有已知位为 1 时，对应的可转向位才有意义。 |
| `trailer_axle_type`、`trailer_config_reason` | 本例均为 `steerable`。全部车轮明确不可转向时轴型为 `fixed`，无法判断时为 `unknown`。 |
| `trailer_mean_z_m`、`trailer_hook_z_m`、`trailer_span_m` | 约 3.00731、−5.06578、8.07309。缺轮位时均值为空，缺均值或连接点时距离为空。 |
| `axle_z_m`、`drawbar_m` | 本例均为 `null`。只有满足固定轴模型条件时才写入。 |

空配置和摘挂均清除旧挂车数据，原因分别为 `empty` 和 `detached`。未收到配置为 `no_config`，旧样本为 `legacy`。缺轮数、轮位、转向标志或连接点时，可检查 `missing_count`、`missing_position`、`missing_steer`、`missing_hook` 及各掩码。首期末轴可转向车组按[标定与保护约定](adr/0012-lyon-tradeaux-steerable-trailer.md)核验。其它可转向布局以 `STEERABLE_TRAILER` 拒启，轴型未知以 `UNKNOWN_TRAILER_AXLES` 拒启，固定轴几何不完整或无效以 `INVALID_TRAILER_GEOMETRY` 拒启。

## 录制一次尝试

1. 按 [README](../README.md) 安装。完全退出 Steam，从 PowerShell 设置 `$env:DOCKPILOT_RECORD='1'` 后从同一终端启动 Steam，再正常启动 ETS2。仅需内存观测时改设 `$env:DOCKPILOT_OBSERVE='1'` 并取消录制变量。两个开关都只接受精确的 `1`。默认关闭录制，日志仍会低频记录车组状态和识别结果，不含原始文本或图像。
2. M2 没有驾驶启动键。手动采样以一次后台启动为一次尝试。在货场停车前通过游戏开发者控制台 `sdk reinit` 开始独立样本，完成后 `sdk unload` 或退出游戏。再次加载或后台重启使用新编号。录制开启时从后台启动就记录遥测，游戏处于前台、有任务、未暂停时才采集窗口图像。Windows 可能显示捕获边框。画面可包含私人信息，请只在需要采样时录制。完全退出 Steam 后用普通环境重新启动即可关闭。
3. 每个文件名是一个片段的录制编号 `recording_id`，与驾驶启动请求的 `attempt_id` 分开。退出后在包目录操作，替换示例数字。日志和录制各自独立，单独导出的文件、标定模板需自行保管和清理。

```powershell
Get-ChildItem "$env:LOCALAPPDATA\DockPilot\recordings" -Filter *.dpr
.\dockpilot-replay.exe replay 546356990547 | Set-Content -Encoding UTF8 observations.jsonl
.\dockpilot-replay.exe frame 546356990547 42
.\dockpilot-diag.exe export 134421480989465827 546356990547
.\dockpilot-replay.exe clear 546356990547
```

`replay` 逐条输出 JSON Lines。按 `observation_id` 找到有 `frame_us` 的行，`frame` 将该画面另存到当前目录的 `录制编号-观测编号.png`，已存在则失败。只打开自己采集的本地 x64 调试文件。损坏、截断、版本不兼容或写入中可能无法回放，检查退出码。日志导出中的 `observed` 表示有观测记录。回放的车辆轨迹不会响应新指令。

### 画面采样与写入积压

未加载货场标定的手动录制使用 DPRC。每秒约保存 5 张 JPEG 画面，质量为 90，等比缩小至 1920 × 1080 以内，小图保持原尺寸。游戏显示、实时识别和遥测采样频率不变。目标为每分钟 100～150 MB，实际占用随场景变化。录制文件不设总大小或时长上限。开始前请检查 `%LOCALAPPDATA%` 所在磁盘的可用空间。正常退出游戏时，插件会给录制后台最多 3 秒收尾。强制结束进程可能导致末尾数据不完整。

使用同包新版回放工具读取 DPRC，旧文件仍可读取。有画面的行会列出游戏窗口尺寸 `original_width`、`original_height` 和存储尺寸 `stored_width`、`stored_height`。取帧时按存储尺寸转存 PNG，无法恢复压缩前的细节。加载视觉模板后，回放会将缩小的画面放回原窗口坐标系做近似复核。建立像素级标定请使用游戏原始分辨率的无损截图。已加载货场标定的片段和驾驶尝试需复核净空、决策时序，保留原始分辨率 PNG，可能占用数 GB/分钟。

- 独立线程按顺序压缩和写盘。除正在写入的画面外，队列最多保留下一张待编码画面和最新画面。压缩跟不上时，跳过中间画面，保留原观测编号、遥测批次和当时的识别结果。每个片段第一次因积压跳过画面会记录 `recording.sampled` 和对应的 `data.observation_id`。按时间采样不触发该事件。
- 回放中 `frame_us` 为空表示该条没有可提取的画面。只对有画面的观测运行 `frame`。原始识别字段 `original_*` 不能替代缺失的图像证据。跳帧可能改变离线识别的时序，不能据此单独判定停靠认可。
- 如果写盘停顿太久，连 256 份待写观测都已排满，当前片段到此结束。日志记录 `recording.failed / RECORDING_BACKLOG` 和首个缺失的观测编号。有空间后自动另开片段，观测编号保留实际间隔。复查时请同时查看后续录制编号。
- 如果文件无法打开或写入失败，会记录 `recording.failed / WRITE_FAILED` 并停止本次后台进程的录制。请检查可用空间与写权限，解决问题后再启动录制。日志中的录制编号不保证已写盘。

### 单独回放或清除一次驾驶尝试

显式开启录制时，后台收到新入库尝试或切回手动驾驶会另起片段。驾驶片段使用 DPRB，在文件头保存游戏运行编号 `run_id` 和本次 `attempt_id`。两次请求之间的手动调整单独录制。切换时过期的画面不写入新片段，保留观测编号，回放时 `frame_us` 为空。

退出游戏后，按同一次请求的两个编号操作。以下第一条命令按录制编号顺序回放匹配的所有片段，第二条会删除这些片段，请按需单独执行。

```powershell
.\dockpilot-replay.exe replay-attempt 134421480989465827 546356990547
.\dockpilot-replay.exe clear-attempt 134421480989465827 546356990547
```

回放输出同时列出两个编号和 `recording_id`。单个片段仍可按录制编号回放、取帧、[预计算](precompute.md)或清除。没有匹配片段时命令失败。文件头缺失归属信息时不会按尝试清除。录制中断时可能只有部分片段，批量操作出错后请检查剩余文件和退出码。手动样本及 DPR1 至 DPR4 旧片段仅按录制编号操作。

协议 v9 和 DPRA、DPRB、DPRC 在 688 字节的 DPR7、DPR8、DPR9 样本末尾追加动态轮角，样本长 744 字节。索引与轮位一致。`trailer_angle_subscribed` 为订阅成功掩码，`trailer_angle_mask` 为本帧有效掩码，`trailer_angles_rad` 按索引给出弧度（俯视左转为正），缺测为 null。有效值共用该帧的 `trailer_angles_us`，不跨帧补值。旧样本的两个掩码为零、时刻为空，不能由此推断末轴锁止。

DPR7、DPR8、DPR9 分别沿用 DPR4、DPR5、DPR6 的画面和归属规则，在遥测末尾追加挂车配置。工具仍可读取早期 M2 的 296 字节样本和 DPR1 至 DPR6 的 504 字节样本。旧录制保留已有的轮数、轴心和连接距离，转向属性和原始轮位保持未知，不能用于确认固定轴车组匹配。版本与样本长度不匹配时拒绝回放。

切换货场或低帧率暂停后恢复录制会生成新的 `recording_id`。新录制保留后台进程内连续的 `observation_id`，可直接按日志中的两个编号取帧。没有保存起始编号的旧文件仍从 1 编号，复核旧文件时请对照 `frame_us`。

从 DPR4 起逐帧保存指令有效期。使用相同标定回放时，入库尝试中的帧按 160 ms 指令窗口复核停车余量，手动画面按实际观测龄复核。DPR1 至 DPR3 未记录这个区别，回放沿用实际观测龄，可能低估入库期间的侵入风险。请对照当时导出的 `available_m`、`required_m` 和 `world_reason`。

### 只读复核单次决策

保留 DPRB 片段、同次运行的本地插件和后台日志，以及匹配的货场、视觉和控制标定。退出后按录制编号复核。

```powershell
.\dockpilot-replay.exe decisions 546356990547
```

每条观测附带 `decision`。工具核对入库授权及其撤销、进程实例、任务、目标和采集时间，用 `observation_id` 与 `original_command_id` 对照日志里的 `maneuver`。日志只记录部分决策。每个符合条件的静止时刻独立使用原决策的观测龄，重新运行入库决策逻辑。

- `planning` 表示复算了首次规划。可按 `plan_id` 对照复算路径长度 `path_m` 和原记录 `original_path_m`。
- `waiting` 表示复算出遇阻等待。比较 `reason_code` 和 `original_reason_code`。录制未保存倒计时实际显示的证据，`countdown` 始终为 `unknown`。
- 未匹配到授权、观测或决策，手动和旧版片段，以及需要连续跟踪、恢复或停车确认的阶段，均保留 `unknown`。文件损坏或标定不兼容时检查退出码。

回放不会提交驾驶输入、推进车组、写入规划缓存或判断自动入库成功。连续控制、超时、恢复和接管请用闭环仿真与实机另行验证。

## 用人工样本建立模板

首次可以不放模板，保留图像供复查。固定游戏版本、窗口分辨率、UI 缩放和语言，用提取的完整窗口 PNG 原比例裁剪下列小图。保存在 `%LOCALAPPDATA%\DockPilot\profile`，使用同目录纯文本 `profile.txt` 指明位置。第一行依次是固定 SDK 原点 X₀、Z₀ 和整图宽高，其余各行依次给出以下五张模板在整图内的左上角像素 x、y。最后可另加一行正整数标定版本，省略时取 1。以下数字仅示意。

```text
100 200 2560 1600
50 80
-1 -1
1650 1100
1650 1100
1650 1100
```

- `view1.png` 和可选的 `view2.png` 取各视角独有的稳定局部特征。第二个视角不用时填 `-1 -1`。避免通用 HUD 或可变化文字。
- `acceptance.png` 取允许本次卸货的完整提示特征。`detach.png` 取普通摘挂，`skip.png` 取跳过停车。覆盖能区分三种语义的文字区域，避开动态背景。不得只裁相同快捷键。固定位置 BGR 平均绝对差小于 12 判为匹配，负例优先。缺失必需模板时停用识别，分辨率或视角不匹配时标为未知。
- 重启后台或直接重跑回放加载新模板。显式提供版本时只接受一个正整数，非法版本会禁用在线识别并使回放报错。回放固定使用录制时原点，`original_*` 是录制时结果，可与当前重算结果比较。首次未标定时原点为 (0, 0)。

### 里昂弧角诊断

复核里昂样本时，将外部视角配在 `view1.png`，侧方近景配在 `view2.png`。两者均检查近景绿色弧角，前者还检查远景白色成对弧角和三排几何，后者还检查驾驶室旁的白色弧角。第一视角模板必填。缺少配置、两张模板同时匹配或都不匹配，均为 `unknown_view`。切换视角或从未知视角恢复的首帧为 `view_changed`。这些帧不报告弧角或停靠认可。[离线初标](lyon-survey.md)的裁剪配置不会自动加载为在线模板。

弧角识别限于 1920 × 1080 和 3840 × 2160。模板坐标使用原始窗口。4K 帧缩至 1920 × 1080 检测，在线日志和普通回放的弧角坐标乘 2 返回原窗口，朝向不变。DPR9 普通回放先把 JPEG 放大匹配原窗口模板，结果可能与存储画面直接检测略有差异。例如 `survey` 的 (685, 747) 对应 4K 窗口约 (1370, 1494)。

- `arc_candidates` 是可见弧角候选数，`visible_arcs` 逐个列出质心 `px`、颜色 `color` 和评分 `score`。评分是亮区像素 x、y 相关系数的绝对值，表示倾斜程度，不能当作识别概率。近景、远景下限分别为 `near_score_min`、`far_score_min`，上限均为 `arc_score_max`。
- `arc_status` 分为未检出 `none`、局部可见 `partial`、完整框 `complete` 和多解 `ambiguous`。`arc_reason` 区分无弧角、几何不足、唯一解、多框、弧角冲突和搜索超限。远景初筛白色连通区域数 `white_components` 超过 100，或任一方向配对数超过 64 时，报告 `candidate_limit`，保留已验证的角，离线 `outlines` 为空值。仅完整框给出 `center_px` 和 `front_rad`。
- 里昂 Tradeaux 仅在完整六角唯一且无四边形冲突时向投影提供首尾点。局部弧角不足以确认方向。`score` 仍是四边形评分。停靠认可仍要求同一任务先有无提示基线，再出现本次提示。弧角本身无法授权或确认成功。

## 如何复核

- 采集时间为两进程共享的单调微秒，`sim_time` 是 SDK 模拟微秒。画面按自己的采集时间选最近且不晚于它的遥测，最多保留 64 份。时间重置、暂停状态变化和任务切换隔离旧样本。年龄超过 200 ms、画面时间不递增、像素连续 500 ms 不变、切换视角的首帧均不能给出认可。阈值待实测。
- `subscribed` 和 `available` 分别是订阅成功与本帧有效的位掩码。第 0 到 8 位依次为牵引车位姿、挂车位姿、挂接、速度、转向、挡位、行车制动、驻车制动和油门。
- 原始 `truck_sdk`、`trailer_sdk` 依次保存 X、高度、Z、航向圈数。按 [ADR 0007](adr/0007-articulated-vehicle-model.md) 转成 (X − X₀, Z₀ − Z)，角度为 π/2 + 2πh，归一化到 [−π, π)。4×2 牵引车按车轮局部最大 Z 沿纵向后移至后轴，`rear_known=false` 时保留 SDK 参考点。挂车使用 SDK 参考点。铰接角为牵引车角减挂车角。速度单位 m/s，倒车为负，转向为左正归一化有效输入，尚未换算成前轮角。
- 视觉原型筛选白色或绿色细长四边形，透视拉正后检查轮廓和空心区域。以标记较密的一端为朝向，两端对称时方向未知。中心为整图像素坐标，朝向以画面向右为零、逆时针为正，单位弧度。地面绝对朝向和车位地图标定留到 M4。只有单个、方向明确的框，在同一任务、同一视角、保持连接时先观察到无提示，再出现匹配提示才认可。中心变化需小于 20 像素、方向差小于 0.25 弧度。确认时刻用 `accepted` 首次为真的 `frame_us`。框变绿、普通摘挂、跳过停车或旧提示都不足以确认。
- 相邻画面采集时间相隔超过 200 ms 时，先前的无提示基准作废。恢复后的首帧若已出现允许卸货提示，则记录 `old_prompt`，必须重新看到无提示的同一停车框才能确认新的停靠认可。
- 实机需人工标注相邻位、遮挡、视角切换、任务切换、提示出现与消失、手刹前后，逐帧核对候选数、方向、`visual_reason`、`prompt` 和 `accepted`。另取独立样本验收。如果实机没有可区分的端部标记或提示，保持未确认并调整识别方案。无窗口、失焦、系统阻止捕获等情况查看 `no_frame`。
