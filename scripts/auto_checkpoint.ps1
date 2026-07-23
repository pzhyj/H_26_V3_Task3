# auto_checkpoint.ps1 - Agent 改完文件后调用,自动提交为 auto: 快照
param(
    [Parameter(Mandatory = $false)]
    [string]$Intent = "checkpoint"
)
$ErrorActionPreference = "Stop"
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8

$gitRoot = git rev-parse --show-toplevel 2>$null
if (-not $gitRoot) {
    Write-Host "[X] current dir is not a git repo" -ForegroundColor Red
    exit 1
}
$status = git status --porcelain
if (-not $status) {
    Write-Host "[i] working tree clean, no checkpoint needed" -ForegroundColor Yellow
    exit 2
}
git add -A | Out-Null
$msg = "auto: $Intent"
$msgPath = Join-Path $gitRoot ".git\AUTO_CHECKPOINT_MSG.txt"
[System.IO.File]::WriteAllText($msgPath, $msg, (New-Object System.Text.UTF8Encoding $false))
$output = git commit -F $msgPath 2>&1
Remove-Item $msgPath -Force -ErrorAction SilentlyContinue
if ($LASTEXITCODE -ne 0) {
    Write-Host "[X] commit failed:" -ForegroundColor Red
    Write-Host $output
    exit 1
}
$shortHash = git rev-parse --short HEAD
Write-Host "[OK] auto-checkpoint created" -ForegroundColor Green
Write-Host "     intent: $Intent"
Write-Host "     commit: $shortHash"
Write-Host "     files changed: $(($status | Measure-Object).Count)"
exit 0