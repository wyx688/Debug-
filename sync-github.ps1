<#
  sync-github.ps1  -  push every configured folder to its own branch of a GitHub repo.

  Safe to run on a schedule (e.g. every 10 minutes by Task Scheduler):
    * commits only when something really changed
    * pulls --rebase before pushing, so a second machine cannot silently break it
    * one folder = one branch (branches have unrelated histories)

  Config: sync.config.json next to this script.
#>

param(
    [string]$ConfigPath = (Join-Path $PSScriptRoot 'sync.config.json')
)

$ErrorActionPreference = 'Continue'
$ProgressPreference    = 'SilentlyContinue'

if (-not (Test-Path -LiteralPath $ConfigPath)) {
    Write-Host "config not found: $ConfigPath"
    exit 2
}

$cfg = Get-Content -LiteralPath $ConfigPath -Raw -Encoding UTF8 | ConvertFrom-Json

$logDir = Join-Path $PSScriptRoot 'logs'
if (-not (Test-Path -LiteralPath $logDir)) { New-Item -ItemType Directory -Path $logDir | Out-Null }
$logFile = Join-Path $logDir ('sync-{0}.log' -f (Get-Date -Format 'yyyyMMdd'))

function Write-Log([string]$msg) {
    $line = '{0}  {1}' -f (Get-Date -Format 'HH:mm:ss'), $msg
    Add-Content -LiteralPath $logFile -Value $line -Encoding UTF8
    Write-Host $line
}

# run git in a folder, return exit code + combined output
function Invoke-Git([string]$workDir, [string[]]$gitArgs) {
    $out = & git -C $workDir @gitArgs 2>&1
    $code = $LASTEXITCODE
    return [pscustomobject]@{
        ExitCode = $code
        Output   = (($out | ForEach-Object { "$_" }) -join "`n").Trim()
    }
}

$failures = 0

foreach ($repo in $cfg.Repos) {

    $remote = [string]$repo.Remote
    if ([string]::IsNullOrWhiteSpace($remote) -or $remote -like '*<*') {
        Write-Log "SKIP repo: 'Remote' is still a placeholder in sync.config.json"
        continue
    }

    foreach ($item in $repo.Folders) {

        $path   = [string]$item.Path
        $branch = [string]$item.Branch
        Write-Log "=== $path  ->  branch '$branch'"

        if (-not (Test-Path -LiteralPath $path)) { Write-Log '  SKIP: folder not found'; $failures++; continue }

        # ---- 1. init the local repo -------------------------------------------------
        if (-not (Test-Path -LiteralPath (Join-Path $path '.git'))) {
            $r = Invoke-Git $path @('init', '-b', $branch)
            if ($r.ExitCode -ne 0) { Write-Log "  FAIL git init: $($r.Output)"; $failures++; continue }
            Write-Log '  git init: ok'
        }

        # ---- 2. make sure origin points at the right place --------------------------
        $r = Invoke-Git $path @('remote', 'get-url', 'origin')
        if ($r.ExitCode -ne 0 -or [string]::IsNullOrWhiteSpace($r.Output)) {
            $r = Invoke-Git $path @('remote', 'add', 'origin', $remote)
            if ($r.ExitCode -ne 0) { Write-Log "  FAIL remote add: $($r.Output)"; $failures++; continue }
            Write-Log '  remote origin: added'
        }
        elseif ($r.Output -ne $remote) {
            $r = Invoke-Git $path @('remote', 'set-url', 'origin', $remote)
            if ($r.ExitCode -ne 0) { Write-Log "  FAIL remote set-url: $($r.Output)"; $failures++; continue }
            Write-Log '  remote origin: updated'
        }

        # ---- 3. be on the wanted branch (create it as an orphan if needed) ---------
        $cur = Invoke-Git $path @('rev-parse', '--abbrev-ref', 'HEAD')
        if ($cur.ExitCode -ne 0 -or $cur.Output -ne $branch) {
            $hasLocal = Invoke-Git $path @('show-ref', '--verify', '--quiet', "refs/heads/$branch")
            if ($hasLocal.ExitCode -eq 0) {
                $r = Invoke-Git $path @('checkout', $branch)
            }
            else {
                $r = Invoke-Git $path @('checkout', '--orphan', $branch)
                if ($r.ExitCode -eq 0) {
                    # drop the previous branch's index so the new branch starts clean
                    Invoke-Git $path @('rm', '-rf', '--cached', '.') | Out-Null
                }
            }
            if ($r.ExitCode -ne 0) { Write-Log "  FAIL checkout ${branch}: $($r.Output)"; $failures++; continue }
            Write-Log "  switched to branch '$branch'"
        }

        # ---- 4. stage + commit only if something changed ---------------------------
        $r = Invoke-Git $path @('add', '-A')
        if ($r.ExitCode -ne 0) { Write-Log "  FAIL git add: $($r.Output)"; $failures++; continue }

        $st = Invoke-Git $path @('status', '--porcelain')
        if ([string]::IsNullOrWhiteSpace($st.Output)) {
            Write-Log '  no changes'
        }
        else {
            $n = ($st.Output -split "`n").Count
            $msg = 'auto: ' + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss') + " ($n files)"
            $c = Invoke-Git $path @('commit', '-m', $msg)
            if ($c.ExitCode -ne 0) {
                # nothing staged (e.g. only ignored files) -> not an error
                if ($c.Output -match 'nothing to commit|no changes added') { Write-Log '  no changes' }
                else { Write-Log "  FAIL git commit: $($c.Output)"; $failures++; continue }
            }
            else { Write-Log "  committed: $msg" }
        }

        # ---- 5. pull --rebase if the remote branch already exists ------------------
        $ls = Invoke-Git $path @('ls-remote', '--heads', 'origin', $branch)
        if ($ls.ExitCode -eq 0 -and -not [string]::IsNullOrWhiteSpace($ls.Output)) {
            $p = Invoke-Git $path @('pull', '--rebase', '--autostash', 'origin', $branch)
            if ($p.ExitCode -ne 0) { Write-Log "  WARN pull --rebase: $($p.Output)" }
        }

        # ---- 6. push ---------------------------------------------------------------
        $push = Invoke-Git $path @('push', '-u', 'origin', $branch)
        if ($push.ExitCode -ne 0) {
            Write-Log "  FAIL push: $($push.Output)"
            $failures++
        }
        else {
            Write-Log '  pushed: ok'
        }
    }
}

Write-Log "done, failures=$failures"
exit ([int]($failures -gt 0))
