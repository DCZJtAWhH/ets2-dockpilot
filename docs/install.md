# DockPilot 本地开发预览包

**未发布，保持手动驾驶。** 当前没有通过实机验收的游戏构建、货场、车组、操作设备或画面配置。包内 `calibration/catalog.txt` 只有格式标记 `DP1`。此包供验证双进程启停、拒启和诊断，不能用于自动入库。不包含模拟宿主、测试插件、合成标定或玩家数据。

适用目标为 Windows 11 x64、Steam 单机 ETS2 1.62.x 的具体构建、真实自动挡和键盘。[首期里昂 Tradeaux 车组](adr/0012-lyon-tradeaux-steerable-trailer.md) 的挂车末轴可转向，当前预览包能记录其静态配置，自动入库仍拒启。游戏更新后需重新核对构建、车组、光照、分辨率和视角。待命只表示后台已就绪。请保留默认设置，勿启用开发用演练、输入或录制开关。

## 安装与启动

1. 退出 ETS2。在 Steam 库选择游戏，打开“管理 → 浏览本地文件”，复制包含 `bin` 的游戏根目录。
2. 仅使用可信来源的压缩包。使用 Windows PowerShell 的 `Get-FileHash` 与制包时留存的 SHA-256 核对，再完整解压到独立目录。哈希用于发现文件损坏。缺少 x64 Visual C++ 运行库时，检查同包 `vc_redist.x64.exe` 的 Microsoft 数字签名，再手动运行它。无需安装开发环境或联网。
3. 在解压目录打开 Windows PowerShell。将下面的示例路径改为第 1 步的根目录。安装脚本需要该目录写入权限。

```powershell
$game = 'D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2'
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\setup.ps1 -Game $game -Action Install
```

4. 看到安装完成提示后，从 Steam 正常启动，按游戏提示允许 SDK。无需启用普通资源模组或手工启动后台。在有遥测的场景中检查文档目录下的 `Euro Truck Simulator 2\game.log.txt`，应出现 DockPilot 和 `STANDBY`。任务管理器中应只有一个无窗口的 `dockpilot-core.exe`，退出游戏后应消失。上述 Steam 行为仍待实测。若见 `START_FAILED`，先检查运行库与安装完整性，继续手动驾驶。

## 升级与卸载

升级时退出游戏，将新包解压到另一目录，在新目录重复安装命令。仅支持同一布局的预览包升级。脚本核对安装清单并成套替换 `bin\win_x64\plugins` 下的 `dockpilot.dll`、`dockpilot-core.exe`、`opencv_world4120.dll`、`calibration\catalog.txt` 及 `dockpilot-preview.json`。若曾手工部署、与其他插件同名或文件被改动，先核实归属并备份，勿强行覆盖共享文件。若更新中途断电，保留 `bin\win_x64\dockpilot-backup-*` 和安装目录内的文件，核对清单，恢复原套后再重试。

退出游戏，在解压目录设置同一个 `$game` 后运行下列命令卸载。保留其他插件、共享运行库和本地诊断。若不再需要，可另行删除解压包。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\setup.ps1 -Game $game -Action Uninstall
```

## 本地诊断

日志按游戏运行编号存放在 `%LOCALAPPDATA%\DockPilot\logs`。在解压目录执行以下命令，将示例编号换成日志目录名和提示中的入库尝试编号。拒启也有编号。

```powershell
Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory
.\dockpilot-diag.exe export 134421480989465827 546356990547 | Set-Content -Encoding UTF8 attempt.jsonl
```

多次尝试可按[离线诊断与发布验收](report.md)汇总。导出内容含两端事件与脱敏摘要，不含画面，不自动上传。末行 `gaps` 表示记录缺口，`unknown` 表示证据不足。需要时检查后自行分享。退出游戏后运行 `.\dockpilot-diag.exe clear` 会移除所有已关闭的运行日志，已单独导出的文件自行保管。

## 维护者制包

在仓库根目录按 README 使用 VS 2022 x64 完成 Release 构建。需要完整的 OpenCV 4.12 和 SCS SDK 1.17 目录及 Visual Studio 的 v143 x64 可再发行组件。运行下列命令生成 `build\vs\package\DockPilot-<版本>-preview-x64.zip` 并留存输出的 SHA-256。脚本使用全新的 CMake 安装目录，拒绝非空兼容清单。对外分发前须单独核对第三方许可、运行库再分发授权、签名和实机发布门槛。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\packaging\build.ps1
```
