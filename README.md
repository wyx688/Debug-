# 把文件夹提交到 GitHub 的不同分支

三个文件：

| 文件 | 作用 |
|---|---|
| `push-to-github.bat` | **日常用这个**。把文件夹拖上去（或双击后输入路径），就提交并推送到指定分支 |
| `push-to-github.ps1` | 上者的实际逻辑（Unicode 安全，中文路径/中文提示都正常） |
| `sync-github.ps1` + `sync.config.json` | 无人值守版：一次配置多个文件夹，挂计划任务定时自动提交 |

## 一、日常手动提交（推荐）

1. **第一次运行**：双击 `push-to-github.bat`，它会问一次 GitHub 仓库地址，填完存到同目录的 `repo-url.txt`，以后不再问。
   例：`https://github.com/ElowenYX/myrepo.git`（仓库要先在 GitHub 上建好，**空仓库**即可，不要勾 README）
2. **以后每次**：
   - 把文件夹**直接拖到 `push-to-github.bat` 上**，或者双击后输入/粘贴路径；
   - 分支名直接回车就用文件夹名（空格自动换成 `-`），也可以自己输，比如 `stm32`；
   - 看到 `[成功] 已推送到分支 xxx` 就好了。

第一次推送时会弹 GitHub 登录窗口，登录一次后凭据存在 Windows 凭据管理器里，之后不再弹。

命令行也能用：

```powershell
# 指定分支，不弹交互
powershell -NoProfile -ExecutionPolicy Bypass -File "D:\AI files\github-sync\push-to-github.ps1" "D:\AI files\STM32F103_Unbrick" -Branch stm32
```

### 它是怎么组织的

GitHub 的分支是整仓库的快照，不是子目录。所以脚本会在**每个文件夹里各自** `git init`，
再推到目标仓库的不同分支（分支用 orphan 建，历史互不相干）：

```
D:\AI files\STM32F103_Unbrick\.git  --push-->  origin/stm32
D:\AI files\work\.git               --push-->  origin/work
```

好处：一个分支只装一个文件夹，互不干扰；换电脑时 `git clone -b stm32 仓库地址` 就能单独拿到那个文件夹。

## 二、无人值守自动提交

想让某几个文件夹每隔一段时间自动同步，就编辑 `sync.config.json`：

```json
{
  "Repos": [
    {
      "Remote": "https://github.com/ElowenYX/你的仓库.git",
      "Folders": [
        { "Path": "D:\\AI files\\STM32F103_Unbrick", "Branch": "stm32" },
        { "Path": "D:\\AI files\\work",              "Branch": "work" }
      ]
    }
  ]
}
```

先手动跑一次（完成登录），再挂计划任务：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "D:\AI files\github-sync\sync-github.ps1"

schtasks /Create /TN "GitHub-AutoSync" /SC MINUTE /MO 10 /F ^
  /TR "powershell -NoProfile -WindowStyle Hidden -ExecutionPolicy Bypass -File \"D:\AI files\github-sync\sync-github.ps1\""
```

`schtasks /Run /TN "GitHub-AutoSync"` 立刻跑一次；日志在 `logs\sync-yyyyMMdd.log`。

## 三、注意

- **只有内容真的变了才提交**，不会定时刷空 commit；提交信息形如 `auto: 2026-11-30 22:30:00`。
- 同一个分支尽量只在一台机器上写；脚本 push 前会 `pull --rebase`，真冲突了会提示，手动处理一次即可。
- 别把编译产物传上去：在文件夹里放个 `.gitignore`，例如

  ```gitignore
  build/
  Debug/
  *.o
  *.axf
  *.bin
  ```

  GitHub 单文件 >50MB 会警告、>100MB 直接拒收。
- 中文分支名 GitHub 支持，但网址里会被转义、不太好认；建议分支名用英文/拼音，比如 `stm32`、`work`。
