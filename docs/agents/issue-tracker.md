# GitHub Issues

使用 `gh` 在 `DCZJtAWhH/ets2-dockpilot` 管理需求、规格和任务。
每次会话首次创建 Issue 前，运行 `gh repo view --json nameWithOwner` 核对目标仓库。若不一致，先向用户确认。

## 常用操作

- 发布需求或任务用 `gh issue create --title "标题" --body-file <文件>`。
- 读取任务用 `gh issue view <编号> --json number,title,body,labels,comments`。
- 列出待处理任务用 `gh issue list --state open`，可用 `--label` 筛选。
- 添加或移除标签用 `gh issue edit <编号> --add-label <标签>` 或 `--remove-label <标签>`。
- 关闭前先用 `gh issue comment <编号> --body "原因"` 说明，再运行 `gh issue close <编号>`。

## 子任务和依赖

创建子任务时加 `--parent <父任务编号>`。用 `gh issue edit <任务编号> --add-blocked-by <前置任务编号>` 记录依赖。
若无法使用原生关联，在正文顶部写 `Part of #<编号>` 或 `Blocked by: #<编号>`。所有前置任务关闭后才算解除阻塞。

## Pull requests as a triage surface

**PRs as a request surface: no.**

外部 PR 默认不进入需求分诊队列。若改为 `yes`，用 `gh pr` 按相同的标签和流程处理。
