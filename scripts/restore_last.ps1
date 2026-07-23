# restore_last.ps1 - 用户说"恢复上一版"时调用,自动 git reset --hard HEAD~N
param(
    [Parameter(Mandatory = $false)]
    [int]$N = 1,
    [Parameter(Mandatory = $false)]
    [switch]$All
)
$ErrorActionPreference = "Stop"
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8

$gitRoot = git rev-parse --show-toplevel 2>$null
if (-not $gitRoot) {
    Write-Host "[X] current dir is not a git repo" -ForegroundColor Red
    exit 1
}

if ($All) {
    $allCommits = git log --pretty=format:"%H|%s" | ForEach-Object {
        $parts = $_ -split "\|", 2
        [PSCustomObject]@{ Hash = $parts[0]; Subject = $parts[1] }
    }
    $lastNonAuto = $allCommits | Where-Object { $_.Subject -notmatch "^auto:" } | Select-Object -Last 1
    if (-not $lastNonAuto) {
        Write-Host "[X] no non-auto: commit found" -ForegroundColor Red
        exit 1
    }
    $targetHash = $lastNonAuto.Hash
    Write-Host "[i] -All mode: target = $targetHash ($($lastNonAuto.Subject))" -ForegroundColor Cyan
} else {
    if ($N -lt 1) {
        Write-Host "[X] -N must be >= 1" -ForegroundColor Red
        exit 1
    }
    $targetHash = "HEAD~$N"
    Write-Host "[i] rolling back $N commit(s)" -ForegroundColor Cyan
}

Write-Host ""
Write-Host "About to roll back these commits:" -ForegroundColor Yellow
$rangeExpr = "$targetHash..HEAD"
& git log --oneline $rangeExpr
Write-Host ""

$uncommitted = git status --porcelain
if ($uncommitted) {
    Write-Host "[!] WARNING: working tree has uncommitted changes" -ForegroundColor Red
    Write-Host "    (these will be wiped by --hard, but reflog can recover)" -ForegroundColor Red
    Write-Host ""
}

$output = git reset --hard $targetHash 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "[X] reset failed:" -ForegroundColor Red
    Write-Host $output
    exit 1
}

$newHash = git rev-parse --short HEAD
$newSubject = git log -1 --pretty=format:"%s"
Write-Host "[OK] rolled back" -ForegroundColor Green
Write-Host "     current HEAD: $newHash $newSubject"
Write-Host ""
Write-Host "[i] escape hatch: recover within 30 days via:" -ForegroundColor Cyan
Write-Host "    git reflog"
Write-Host "    git reset --hard <hash>"
exit 0