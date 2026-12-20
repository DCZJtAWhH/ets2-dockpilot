## 构建目录

所有构建都使用仓库根目录下的 `build/<名称>/`，例如 `build/vs/`、`build/ninja/`。临时或专项构建也使用独立子目录。构建产物、测试日志和打包文件都放在对应子目录内，`build/` 本身只存放子目录。

## Agent skills

### Issue tracker

使用 GitHub Issues 跟踪需求和任务。详见 `docs/agents/issue-tracker.md`。

### Triage labels

使用五个默认分诊标签。详见 `docs/agents/triage-labels.md`。

### Domain docs

采用单一领域布局（single-context）。详见 `docs/agents/domain.md`。
