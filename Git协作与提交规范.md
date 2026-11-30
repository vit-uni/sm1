# Git 协作与提交规范

> 适用范围：ESP-IDF 嵌入式项目（NimBLE_GATT_Server）
> 目标：让每次提交都可读、可回溯、可回滚，避免"改崩了不知道是哪次"。

---

## 0. 一分钟速查

| 我想做什么 | 命令 |
| --- | --- |
| 看改了哪些文件 | `git status` |
| 看具体改了什么 | `git diff` |
| 暂存全部改动 | `git add .` |
| 只暂存部分改动 | `git add -p` |
| 提交 | `git commit -m "fix(sensor): 修正霍尔方向表"` |
| 拉取远端最新 | `git pull --rebase` |
| 推送 | `git push` |
| 撤销某个文件的改动 | `git checkout -- 文件名` / `git restore 文件名` |
| 取消暂存 | `git restore --staged 文件名` |
| 改上一次的提交信息 | `git commit --amend` |
| 暂存手头工作、切分支 | `git stash` → `git stash pop` |
| 撤销已推送的提交 | `git revert <commit>` |

---

## 1. 首次使用：配置身份（只做一次）

```bash
git config --global user.name "你的名字"
git config --global user.email "你的邮箱"
```

> 提交作者信息会永久写入历史，名字建议用真名或团队统一昵称。

### 1.1 换行符（Windows 必看）

团队必须统一，否则会出现"整个文件每一行都变红"的假改动。

```bash
# Windows 推荐
git config --global core.autocrlf true

# macOS / Linux 推荐
git config --global core.autocrlf input
```

如果发现某次 `git diff` 显示整个文件都被修改，但内容其实没变，先检查换行符：

```bash
git diff --stat          # 看改动规模
git diff --ignore-all-space   # 忽略空白差异再看
```

**这种情况不要提交**，先和同事确认换行符配置。

### 1.2 推荐别名（可选，能省很多打字）

```bash
git config --global alias.st status
git config --global alias.co checkout
git config --global alias.br branch
git config --global alias.lg "log --oneline --graph --decorate --all"
git config --global alias.last "log -1 --stat"
```

---

## 2. 日常提交流程（五步走）

```bash
# 1) 看状态：哪些文件变了、哪些是新文件
git status

# 2) 看内容：确认每一行改动都是你有意为之
git diff

# 3) 暂存：推荐交互式，一行一行确认
git add -p
#    或者按文件暂存
git add main/src/control/motion_mode.c

# 4) 提交：写清楚"为什么改"
git commit -m "fix(sensor): 修复霍尔从全高状态跳出时方向丢失"

# 5) 先同步再推送
git pull --rebase
git push
```

**第 2 步和第 3 步不能省。** 大部分"提交了不该提交的东西"都发生在这里。

---

## 3. 提交信息规范

### 3.1 格式

```
<类型>(<范围>): <一句话说明>

（可选正文：为什么改、影响范围、注意事项）
```

### 3.2 类型

| 类型 | 用途 |
| --- | --- |
| `feat` | 新功能 |
| `fix` | 修复 bug |
| `refactor` | 重构，不改变行为 |
| `perf` | 性能优化 |
| `docs` | 只改文档 |
| `style` | 格式、空格、换行，不改逻辑 |
| `test` | 测试相关 |
| `chore` | 构建脚本、依赖、配置 |

### 3.3 范围（本项目常用）

`ble` / `motion` / `sensor` / `motor` / `bat` / `app` / `driver` / `test`

### 3.4 好例子 vs 坏例子

```bash
# 好
feat(motion): 17 个模式的行程表改为 cm 驱动，脉冲数运行时派生
fix(sensor): 霍尔从 state=7 跳出时方向丢失，bad 计数虚高
refactor(ble): gatt_svc 合并重复的直控电机与停止逻辑
docs(readme): 补充烧录步骤和依赖版本

# 坏（信息量为零，回滚时无法判断影响面）
update
修改
提交一下
111
```

### 3.5 一条提交只做一件事

- 修 bug 和改格式**不要**混在同一个提交里
- 重构和新增功能**不要**混在同一个提交里
- 拆不开怎么办？用 `git add -p` 分两次提交

---

## 4. 分支策略

```
main          ← 随时可编译、可烧录的稳定版本
  ├── feature/xxx   新功能
  ├── fix/xxx       问题修复
  └── hotfix/xxx    紧急修复（从 main 拉，修完立即回合）
```

### 4.1 开新分支

```bash
git checkout main
git pull --rebase
git checkout -b feature/motion-cm-table
```

### 4.2 合并回主干

```bash
# 合并前先同步，避免冲突堆积
git checkout main
git pull --rebase
git merge --no-ff feature/motion-cm-table
git push
```

> `--no-ff` 会保留分支历史，方便日后看出"这批改动是一个完整功能"。

### 4.3 合并后清理

```bash
git branch -d feature/motion-cm-table          # 删本地
git push origin --delete feature/motion-cm-table  # 删远端
```

---

## 5. 提交前自查清单

- [ ] 能编译通过（`idf.py build` 无 error）
- [ ] 没有把调试代码、临时 `ESP_LOGI`、测试用的死循环带进去
- [ ] `git status` 里没有 `build/`、`sdkconfig`、`managed_components/`
- [ ] `git diff` 里没有整文件换行符变化
- [ ] 提交信息能让人不看代码就大致知道改了什么
- [ ] 改的是硬件相关参数（GPIO、PWM、行程表）时，提交信息里写清依据

---

## 6. 本项目不要提交的内容

`.gitignore` 已覆盖，这里列出原因，避免有人手动 `git add -f` 加进来：

| 路径 | 原因 |
| --- | --- |
| `build/` | 编译产物，几百 MB，随时可重建 |
| `sdkconfig` | 本机 menuconfig 结果，因人而异；团队共享用 `sdkconfig.defaults` |
| `sdkconfig.old` | 旧配置备份 |
| `managed_components/` | 组件管理器自动拉取 |
| `.vscode/`、`*.workspace` | 个人 IDE 配置 |
| `*.bin` / `*.elf` / `*.map` | 固件与中间文件 |
| `compile_commands.json` | 语言服务器生成 |

需要固化配置时，**改 `sdkconfig.defaults` 并提交它**，而不是提交 `sdkconfig`。

---

## 7. 常见场景速查

### 7.1 改错了，还没暂存

```bash
git checkout -- main/src/driver/motor.c    # 丢弃单个文件
git checkout -- .                          # 丢弃全部（危险，确认后再执行）
```

### 7.2 已经 `git add` 了，想撤出暂存区

```bash
git restore --staged main/src/driver/motor.c
```

> 只撤出暂存，文件内容不动。

### 7.3 上一次提交信息写错了

```bash
git commit --amend -m "fix(sensor): 修正霍尔方向判定"
```

> 只能用于**还没推送**的提交，改了要 `git push --force-with-lease`（仅限自己的分支）。

### 7.4 漏了一个文件，想补进上一次提交

```bash
git add 漏掉的文件
git commit --amend --no-edit
```

### 7.5 撤销最近一次提交，但保留代码

```bash
git reset --soft HEAD~1    # 代码保留在暂存区
git reset HEAD~1           # 代码保留在工作区（不暂存）
```

### 7.6 撤销已经推送的提交

**不要用 `reset` + 强推**，会破坏别人的历史。用 `revert`：

```bash
git revert <commit-id>
git push
```

### 7.7 手头改到一半，要切分支救火

```bash
git stash push -m "motion 表改到一半"
git checkout main
# ... 处理完别的事 ...
git checkout feature/motion-cm-table
git stash pop
```

查看所有暂存：`git stash list`

### 7.8 误删了文件，想找回来

```bash
# 已提交过的文件
git checkout -- 路径/文件名

# 连提交都 rollback 了，用 reflog 找回来
git reflog
git checkout <commit-id> -- 路径/文件名
```

### 7.9 只想提交某个文件里的部分改动

```bash
git add -p 路径/文件名
# 按 y/n/s 逐个 hunk 决定
```

这是拆提交最实用的技能，建议练熟。

### 7.10 这行代码是谁写的、为什么这么写

```bash
git blame main/src/driver/sensor.c
git log -p main/src/driver/sensor.c    # 看这个文件的完整变更史
git log --oneline -- main/src/driver/sensor.c
```

### 7.11 不知道哪个提交引入了 bug

```bash
git bisect start
git bisect bad                 # 当前版本是坏的
git bisect good <已知正常的提交>
# 之后每次测试后标记 good / bad，最后会定位到具体提交
git bisect reset
```

---

## 8. 冲突处理

### 8.1 拉取时冲突

```bash
git pull --rebase
# 冲突文件里会看到 <<<<<<< ======= >>>>>>>

# 1) 手动编辑，保留正确的内容，删除冲突标记
# 2) 标记为已解决
git add 冲突文件
git rebase --continue
```

想放弃这次 rebase：`git rebase --abort`

### 8.2 减少冲突的习惯

- 每天开工先 `git pull --rebase`
- 一个功能一个分支，别在 `main` 上长时间改
- 尽量不两个人同时改同一个文件的大段代码
- 大重构提前在群里说一声

---

## 9. 团队铁律

1. **不 force push `main`**。任何情况下都不行。
2. **提交前先 `pull --rebase`**，不要制造无意义的 merge 提交。
3. **一条提交只做一件事**。
4. **提交信息写"为什么"，代码本身表达"怎么做"**。
5. **不提交编译产物和个人配置**。
6. **改硬件参数（GPIO、PWM、行程表、阈值）必须在提交信息里说明依据**，否则后人无法判断这个值能不能动。
7. **公共 API 变更要在提交信息里点名**，让调用方知道要同步改。

---

## 10. ESP-IDF 项目补充

### 10.1 清理后确认

```bash
idf.py fullclean
idf.py build
git status          # 除源码外不应有新增文件
```

### 10.2 版本标记

打标签便于回溯固件对应的代码：

```bash
git tag -a v1.2.0 -m "支持 17 种运动模式，行程表改为 cm 驱动"
git push origin v1.2.0

git describe --tags     # 查看当前代码基于哪个版本
```

### 10.3 排查"上机行为与代码不一致"

先确认烧录的固件与源码同源：

```bash
git status              # 是否有未提交改动
git log -1 --oneline    # 当前提交
idf.py app-flash        # 重新烧录当前代码
```

---

## 附：一天的标准动作

```bash
# 早上
git checkout main
git pull --rebase
git checkout -b feature/xxx

# 开发中，小步提交
git add -p
git commit -m "feat(xxx): ..."

# 收工前
git pull --rebase
git push -u origin feature/xxx

# 完成后
# 发起合并请求 / 或本地 merge 回 main
```
