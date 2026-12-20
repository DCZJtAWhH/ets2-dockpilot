# 离线预计算与搜索

开发人员在完成[货场标定](world.md)后，可在本地回放中为每个目标车位生成单独的缓存。使用已核实的 `WorldModel::observe` 输出。按游戏构建、货场、车组、标定版本和车位分别保存。更换构建、车型、标定或场地时更新版本并重建。文件仅用于同平台、同格式的开发构建。

在包含 `search.hpp` 和 `<fstream>` 的离线工具中使用以下函数。传入已核实的静态档案所对应的场景。

```cpp
bool precompute(const dp::Scene& scene, const char* path) {
    if (scene.reason != "clear") return false;
    dp::Search search;
    std::ofstream file(path, std::ios::binary);
    return search.save(scene, file) && bool(file.flush());
}
```

加载时传入本次目标对应的新场景。在规划线程调用，避开输入回调。

```cpp
void preload(dp::Search& search, const dp::Scene& scene, const char* path) {
    std::ifstream file(path, std::ios::binary);
    if (!search.load(scene, file)) search.prepare(scene);
}
```

- 文件保存格式版本、标定版本、目标编号与位姿、静态场地矩形、车组几何及响应参数、车身矩形、固定障碍前缀、五档转角之间的限速运动基元、四个准备姿态及距离场。加载时根据当前参数重建小型转角表和准备姿态并逐字节核对文件头。距离场以目标为中心，每米一个样本，共 65 × 65 格，超过 3 米按 3 米处理。文件长度、数值范围和校验值必须一致。校验值用于检测意外损坏，仅加载可信本地缓存。
- 失配后旧缓存失效。`plan` 在缓存缺失时也会自动调用 `prepare`。距离场仅供候选排序。执行时仍按当前载重、现场占用、视野和延迟检查整车扫掠。
- 每条候选路线先按换向点生成速度曲线并重新核查，失败后继续搜索。找到可用候选后，在本阶段剩余预算内额外比较最多 64 次队列扩展。优先选择停车后净空余量大的路线。当余量已达一份额外标定误差余量时，依次比较预计行驶与停车耗时、换向次数、累计转角变化。
