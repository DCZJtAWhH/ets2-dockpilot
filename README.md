# ETS2 DockPilot

**首期交付目标**为里昂 Tradeaux 的真实任务全自动入库，使用[沃尔沃 FH 2024 4×2 和末轴可转向三轴厢式半挂车](docs/adr/0012-lyon-tradeaux-steerable-trailer.md)。按 [ADR 0014](docs/adr/0014-model-led-parking.md)，Astra 在停稳时规划全程或下一阶段，本地程序验证方案、生成轨迹并闭环驾驶。到达阶段目标后，模型根据新观测和实际结果继续规划。

**当前进度**　[Astra 规划协议](docs/astra-protocol.md)可离线验证全程、阶段、补视角和保持停车四类回复。[里昂模拟闭环](docs/lyon-astra-simulation.md)使用模型回复替身验证整条轨迹、执行和分阶段重规划，并与本地自由搜索对照。实机标定和[真实任务验收](docs/lyon-m6.md)仍待完成，预览包尚不能驾驶这套车组。

M7 提供[多货场档案与兼容清单](docs/catalog.md)、[离线开发预览包](docs/install.md)和[诊断、性能与独立任务汇总工具](docs/report.md)。预览包仅用于本地验证。默认手动驾驶，真实货场支持清单为空，Steam 实机运行和五场百次验收均待验证。

M6 将[一次入库尝试](docs/parking.md)接入 SDK、识别、[车组与货场标定](docs/world.md)、[规划与控制](docs/maneuver.md)、提示与诊断。当前**没有经过实机验证的支持组合**，正式入库会拒启。仅测试宿主可用合成画面与模拟车组跑闭环。插件和后台需一起更新到协议 v11。回放工具保留旧录制已有的车组几何，缺失的[挂车轮轴属性](docs/observation.md#诊断挂车轮轴遥测)保持未知。

[M4 开发者自动标定](docs/trial.md)默认关闭，只用于独立测试档。里昂指定档已验证只读启动、重载与静止双轮角。受控行驶只通过模拟宿主验证。

M3 增加了[空场低速演练](docs/control.md)。默认仍由玩家驾驶。只有显式启用测试设备、完成键位配置并在停稳时按下启动键，才会获得一次受控测试授权。正式自动入库保持禁用。演练没有路线规划或障碍物检测，尚未实机验收。

观测与录制可独立开启。后台在有货运任务且未暂停时尝试采集游戏前台窗口。只开启观测时画面仅在内存中处理。识别需要本地样本标定，见[录制、回放与实机验收](docs/observation.md)。后续范围见[开发计划](docs/development-plan.md)。

首个实机样本已完成[里昂 Tradeaux 离线初标](docs/lyon-survey.md)。用 `dockpilot-replay survey` 复核六个弧角、提示变化及停靠认可时的车组位姿。该功能仅用于回放，不改变驾驶授权或正式支持清单。

用 [`calibrate`](docs/lyon-m4.md#逐采样复核) 从录制的原始遥测筛选车组、转向和行车制动片段，用 [`yard`](docs/world.md#独立复核货场) 对照候选档案检查目标、障碍、未知区和整车扫掠。两项复核均在本机执行，无需安装候选档案。

[里昂只读场景评估](docs/lyon-astra.md)列出本地视觉基线、Astra 提示词和离线结果校验。可用 Python 3.10+ 标准库运行合成测试。可选的 [Astra 调用工具](docs/lyon-astra.md#可选的-astra-调用)读取本机 `.env`，仅在显式指定 `--send` 时发送画面。

## 构建和自动验证

所有构建都放在仓库根目录的 `build/<名称>/` 下。以下命令使用 `build/vs/`，Ninja 可用 `build/ninja/`，专项构建可另选子目录。打包脚本默认读取 `build/vs/`，使用其他构建目录时传入 `-Build build/<名称>`。ZIP 默认写入对应构建目录的 `package/`。

在 Windows 10 1903+ 或 Windows 11 x64 上使用 VS 2022 的 C++ 桌面工具、Windows SDK、CMake 3.22+ 和 Windows PowerShell。下载并解压 [SCS SDK 1.17](https://download.eurotrucksimulator2.com/scs_sdk_1_17.zip)，指向包含 `include/scssdk_telemetry.h` 的目录。另需 [OpenCV 4.12 Windows x64](https://github.com/opencv/opencv/releases/tag/4.12.0) 预编译包，指向包含 OpenCVConfig.cmake 的 build 目录。准备好后构建和运行期间均无需联网。

```powershell
cmake -S . -B build/vs -G "Visual Studio 17 2022" -A x64 -DSCS_SDK_ROOT=C:/sdk/scs_sdk_1_17 -DOpenCV_DIR=C:/opencv/build
cmake --build build/vs --config Release --parallel
ctest --test-dir build/vs -C Release --output-on-failure
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\packaging\build.ps1
```

MSVC 使用 C++20、/W4 和 /WX。玩家机器需有 x64 Visual C++ 运行库。测试在构建目录下隔离日志，并使用模拟 SDK 宿主加载真实 DLL。可用 `ctest --test-dir build/vs -C Release -R crash -V` 单独复现。

| 用例 | 操作及观察 |
|---|---|
| package、report | 离线预览包安装、升级、卸载、拒启、按组合汇总、性能对照与独立任务门槛 |
| parking_*、display | 按键启动、拒启、制动交接、换向入库、遇阻重检与倒计时、视角、未获认可、失联、退出再发起、完成和按编号导出 |
| bindings、guard、course | 正式 DLL 的默认禁用与键位冲突，控制接口的制动交接、换向和中断，后台演练序列 |
| exercise、takeover | 测试 DLL 与真实后台一起运行，验证 SDK 输入、同向与反向接管、回零及换向驻车 |
| interruption、duplicate | 强制退出驾驶中的后台或用替身重发指令，检查插件独立保护和授权撤销 |
| telemetry、axle_probe、trailer、observation、recorder、replay | 模拟 SDK 传入任务、车轮和各通道，验证跨进程观测、慢盘下的画面采样与遥测连续性、积压恢复、按尝试回放、导出和清除 |
| lifecycle、missing、no_frames | 重复初始化、停用、重载、缺失 EXE，检查单实例、错误提示、延后提示和退出 |
| crash | 连续四次强制结束真实子进程，检查实例、退出证据、重新待命和重启上限 |
| disconnect、timeout、version | 替代后台在握手或心跳时断开管道、停止应答、回复错误版本 |
| probe | 检查两端拒启记录、同一尝试编号、唯一终态和无授权 |
| slow_disk、disk_full、unwritable | 延迟写入、模拟写满、阻断真实目录，核对有界积压、关键事件、失败统计和恢复提示 |
| rotation、export | 轮换、容量与保留期，脱敏导出、去重、截断和缺号，清除时保留打开的文件，跨运行标记中断，宿主突退时回收后台 |

## Steam 实机检查

按[实机验收清单](docs/real-game-acceptance.md)分阶段检查启停、只读采样、空场演练和真实任务。清单附现场记录与逐帧性能空表。

1. 退出游戏，按[安装、升级和卸载说明](docs/install.md)部署 `build/vs/package` 下的开发预览 ZIP。诊断和回放工具保留在解压目录。
2. 从 Steam 正常启动 ETS2，按游戏提示允许 SDK。无需移动或发出驾驶操作。进入能产生遥测帧的场景，在开发者控制台或文档目录下的 `Euro Truck Simulator 2/game.log.txt` 查找 DockPilot。应出现 `STANDBY`，任务管理器中只有一个无主窗口的后台进程。提示通过下一个 SDK 帧回调显示，在无帧期间会延后。
3. 从任务管理器结束本次游戏对应的后台。检查退出提示、新进程、日志中的自检和再次待命。使用已启用的开发者控制台执行 `sdk reinit`、`sdk unload`、`sdk reload`，检查后台数量。退出游戏后应无残留。移走后台 EXE 再启动可复现 `START_FAILED`。实机帧耗时需另测。
4. 可选拒启演练。在 `build/vs/Release` 目录运行 `.\host.exe probe` 即可生成隔离记录。实机演练可在完全退出 Steam 后，从设置了 `$env:DOCKPILOT_PROBE='1'` 的 PowerShell 启动 Steam，再正常启动游戏。每次插件激活仅在首次待命时模拟一次请求，收到 `M1_DISABLED` 和尝试编号。重启后台不会再发。退出 Steam 后在普通环境重新启动可关闭演练。

插件工作线程通过本机限定的重叠 I/O 命名管道握手，验证对端进程、协议版本、实例和递增序号。后台验证运行编号和协议，初始化独立日志并完成通信自检。约每 20 ms 尝试发送最新遥测，空闲约每 200 ms 心跳，单次 I/O 超时 1.5 秒。异常后按 250、500、1000 ms 退避，连续第四次失败提示 `RESTART_LIMIT` 并停用，重新激活插件可重试。运行满 30 秒重置连续失败计数。停用时插件撤销控制并发出信号，工作线程负责清理，作业对象在游戏异常退出时回收后台。

## 诊断和导出

默认目录为 `%LOCALAPPDATA%\DockPilot\logs\<run_id>`。运行编号取游戏进程创建时间，重载保持不变。插件每次激活、后台每次启动使用独立实例。每端异步保存 UTF-8 JSON Lines，UTC 用于检索，单调微秒和实例内序号用于复盘。详见[诊断规范](docs/diagnostics.md)。

在包目录使用 PowerShell，以下编号需换成本次运行目录名和提示中的尝试编号。

```powershell
Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory
.\dockpilot-diag.exe export 134421480989465827
.\dockpilot-diag.exe export 134421480989465827 546356990547 | Set-Content -Encoding UTF8 attempt.jsonl
```

后台启动时会在日志线程检查前一次游戏已关闭的日志，为有请求但无终态的尝试补记 `attempt.interrupted`。若历史文件仍打开、不可读或已被清理，补记可能无法完成。

按编号导出保留运行级上下文和该次尝试，重建允许字段，不包含画面、自由文本、路径或账号。末行摘要中 `gaps` 表示检测到的缺口，`missing_instances` 统计缺失后台日志的实例，`open_plugins` 统计未见停用事件的插件（包括仍在运行的插件）。缺失插件终态的尝试计入 `unknown_attempts`，按尝试导出时结果为 `unknown`。返回码 2 表示参数错误或未找到记录，1 表示操作失败。运行 `.\dockpilot-diag.exe clear` 会清除全部运行已关闭的日志，跳过正在写入的文件。单独导出的文件自行保管。

每端队列上限 128 条，其中 16 条预留给非心跳事件。写入失败时在内存保留待写事件并重试，提示 `DIAGNOSTICS_LIMITED`，恢复后补写失败次数、丢弃量和队列峰值。强制结束或持续无法写入可能丢失未落盘记录。每个文件约 1 MiB 轮换，新建文件时按 30 天和总量 64 MiB 清理最旧的已关闭文件。两端并发轮换或文件仍在使用时，总量可能暂时超出此值。
