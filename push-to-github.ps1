#requires -Version 5.1
<#
  push-to-github.ps1
  把任意文件夹提交并推送到 GitHub 仓库的指定分支。

  用法（由 push-to-github.bat 调用，也可以直接跑）：
    powershell -NoProfile -ExecutionPolicy Bypass -File "push-to-github.ps1" "D:\某个文件夹"
  不带参数时会交互询问路径；分支名默认用文件夹名。
#>

[CmdletBinding()]
param(
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$Target,
    [string]$Branch,
    [switch]$NoPause
)

$ErrorActionPreference = 'Continue'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$cfg  = Join-Path $here 'repo-url.txt'

function Say([string]$text, [string]$color = 'Gray') { Write-Host $text -ForegroundColor $color }

function Invoke-Git {
    param([string]$Dir, [string[]]$GitArgs)
    $out  = & git -C $Dir @GitArgs 2>&1
    $code = $LASTEXITCODE
    [pscustomobject]@{
        Code = $code
        Out  = (($out | ForEach-Object { "$_" }) -join "`n").Trim()
    }
}

# 文件夹被别的账号（例如沙箱账号 CodexSandboxOffline）创建时，git 会报
# "detected dubious ownership" 而拒绝工作；这里直接把所有者改回当前用户。
function Repair-Ownership {
    param([string]$Dir)
    $r = Invoke-Git $Dir @('rev-parse', '--git-dir')
    if ($r.Code -eq 0) { return }
    if ($r.Out -notmatch 'dubious ownership') { return }

    Say '  这个文件夹的所有者不是当前用户（多半是别的账号/沙箱建的），正在修正...' 'Yellow'
    $me = "$env:USERNAME"
    & icacls $Dir /setowner $me 2>&1 | Out-Null
    $r2 = Invoke-Git $Dir @('rev-parse', '--git-dir')
    if ($r2.Code -eq 0) { Say '  所有者已修正，继续。' 'Green'; return }

    & git config --global --add safe.directory $Dir 2>&1 | Out-Null
    $r3 = Invoke-Git $Dir @('rev-parse', '--git-dir')
    if ($r3.Code -eq 0) { Say '  已加入 git safe.directory 白名单，继续。' 'Yellow' }
    else { Say '  [警告] 所有者修正失败，后面可能还会报错。' 'Yellow' }
}

# ---------- 0. 环境检查 ----------
if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
    Say '[错误] 没有找到 git。请先安装 Git for Windows，并确认 git 在 PATH 里。' 'Red'
    if (-not $NoPause) { Read-Host '按回车退出' | Out-Null }
    exit 1
}

Say '============================================================' 'DarkCyan'
Say '           提交文件夹到 GitHub 的指定分支' 'Cyan'
Say '============================================================' 'DarkCyan'

# ---------- 1. 仓库地址（只问一次，记在 repo-url.txt） ----------
$repo = ''
if (Test-Path -LiteralPath $cfg) { $repo = (Get-Content -LiteralPath $cfg -Raw -Encoding UTF8).Trim() }
if ([string]::IsNullOrWhiteSpace($repo)) {
    Say '第一次使用，需要填一次 GitHub 仓库地址（以后会记住）。' 'Yellow'
    $ans  = Read-Host '仓库地址（如 https://github.com/ElowenYX/myrepo.git）'
    $repo = "$ans".Trim()
    if ([string]::IsNullOrWhiteSpace($repo)) {
        Say '[错误] 仓库地址不能为空。' 'Red'
        if (-not $NoPause) { Read-Host '按回车退出' | Out-Null }
        exit 1
    }
    Set-Content -LiteralPath $cfg -Value $repo -Encoding UTF8
}

# ---------- 2. 目标文件夹 ----------
if (-not $Target -or $Target.Count -eq 0) {
    Say ''
    $ans    = Read-Host '请输入要提交的文件夹路径（也可以把文件夹拖到 bat 上）'
    $Target = @("$ans".Trim('"', ' '))
}
$Target = $Target | Where-Object { -not [string]::IsNullOrWhiteSpace($_) }

$failures = 0
$done     = @()

foreach ($rawFolder in $Target) {

    $folder = $rawFolder.Trim('"', ' ')
    if (-not (Test-Path -LiteralPath $folder -PathType Container)) {
        Say "[错误] 文件夹不存在：$folder" 'Red'
        $failures++
        continue
    }
    $folder = (Get-Item -LiteralPath $folder).FullName
    $name   = Split-Path -Leaf $folder
    $defBranch = ($name -replace '\s+', '-')

    Say ''
    Say "------------------------------------------------------------" 'DarkGray'
    Say " 文件夹 : $folder" 'White'

    $branch = "$Branch".Trim()
    if ([string]::IsNullOrWhiteSpace($branch)) {
        $ans    = Read-Host " 分支名（直接回车默认 $defBranch）"
        $branch = "$ans".Trim()
    }
    if ([string]::IsNullOrWhiteSpace($branch)) { $branch = $defBranch }
    Say " 分支   : $branch" 'White'
    Say " 仓库   : $repo" 'White'

    # ---- 修正所有者（有些文件夹是别的账号建的，git 会拒绝访问）----
    Repair-Ownership $folder

    # ---- 本地仓库 ----
    if (-not (Test-Path -LiteralPath (Join-Path $folder '.git'))) {
        $r = Invoke-Git $folder @('init', '-b', $branch)
        if ($r.Code -ne 0) { $r = Invoke-Git $folder @('init'); if ($r.Code -eq 0) { Invoke-Git $folder @('checkout', '-b', $branch) | Out-Null } }
        if ($r.Code -ne 0) { Say "  [错误] git init 失败：$($r.Out)" 'Red'; $failures++; continue }
        Say '  已初始化本地仓库。' 'Green'
    }

    # ---- origin ----
    $r = Invoke-Git $folder @('remote', 'get-url', 'origin')
    if ($r.Code -ne 0 -or [string]::IsNullOrWhiteSpace($r.Out)) {
        Invoke-Git $folder @('remote', 'add', 'origin', $repo) | Out-Null
    }
    elseif ($r.Out.Trim() -ne $repo) {
        Invoke-Git $folder @('remote', 'set-url', 'origin', $repo) | Out-Null
    }

    # ---- 切到目标分支（没有就建 orphan，保持各分支内容互不掺杂）----
    $cur = Invoke-Git $folder @('rev-parse', '--abbrev-ref', 'HEAD')
    if ($cur.Code -ne 0 -or $cur.Out -ne $branch) {
        $has = Invoke-Git $folder @('show-ref', '--verify', '--quiet', "refs/heads/$branch")
        if ($has.Code -eq 0) {
            Invoke-Git $folder @('checkout', $branch) | Out-Null
        }
        else {
            Invoke-Git $folder @('checkout', '--orphan', $branch) | Out-Null
            Invoke-Git $folder @('rm', '-rf', '--cached', '.') | Out-Null
        }
        Say "  已切换到分支 $branch。" 'Green'
    }

    # ---- 提交（有变化才提交）----
    Invoke-Git $folder @('add', '-A') | Out-Null
    $st = Invoke-Git $folder @('status', '--porcelain')
    if ([string]::IsNullOrWhiteSpace($st.Out)) {
        Say '  没有检测到新的改动。' 'DarkGray'
    }
    else {
        $stamp = Get-Date -Format 'yyyy-MM-dd HH:mm:ss'
        $c = Invoke-Git $folder @('commit', '-m', "auto: $stamp")
        if ($c.Code -ne 0) {
            Say "  [错误] 提交失败：$($c.Out)" 'Red'
            if ($c.Out -match 'dubious ownership') {
                Say '         这个文件夹的所有者不是当前用户，右键文件夹 > 属性 > 安全 里把所有者改成自己，或重跑一次本工具让它自动修。' 'Yellow'
            }
            else {
                Say '         通常是没配 git 用户名/邮箱，执行这两条再试：' 'Yellow'
                Say '           git config --global user.name  "你的名字"' 'Yellow'
                Say '           git config --global user.email "你的邮箱"' 'Yellow'
            }
            $failures++
            continue
        }
        Say "  已提交：auto: $stamp" 'Green'
    }

    # ---- 远端已有该分支就先 rebase，避免直接冲突 ----
    $ls = Invoke-Git $folder @('ls-remote', '--heads', 'origin', $branch)
    if ($ls.Code -eq 0 -and -not [string]::IsNullOrWhiteSpace($ls.Out)) {
        $p = Invoke-Git $folder @('pull', '--rebase', '--autostash', 'origin', $branch)
        if ($p.Code -ne 0) { Say "  [警告] pull --rebase 失败，可能有冲突，需要手动处理一次。" 'Yellow' }
    }

    # ---- push ----
    Say '  正在推送到 GitHub ...' 'DarkGray'
    $push = Invoke-Git $folder @('push', '-u', 'origin', $branch)
    if ($push.Code -ne 0) {
        Say "  [失败] 推送失败：$($push.Out)" 'Red'
        Say '         常见原因：仓库地址不对、没权限、断网，或首次登录窗口被关掉。' 'Yellow'
        $failures++
        continue
    }

    $done += [pscustomobject]@{ Folder = $folder; Branch = $branch }
    Say "  [成功] 已推送到分支 $branch" 'Green'
}

# ---------- 3. 汇总 ----------
Say ''
Say '============================================================' 'DarkCyan'
if ($done.Count -gt 0) {
    Say ' 完成：' 'Cyan'
    foreach ($d in $done) {
        Say ("   {0}  ->  分支 {1}" -f $d.Folder, $d.Branch) 'Green'
        Say ("   GitHub 上打开仓库后，左上角切到 {0} 就能看到。" -f $d.Branch) 'DarkGray'
    }
}
if ($failures -gt 0) { Say " 有 $failures 个文件夹处理失败，见上面的红字。" 'Red' }
Say '============================================================' 'DarkCyan'

if (-not $NoPause) { Say ''; Read-Host '按回车退出' | Out-Null }
exit ([int]($failures -gt 0))
