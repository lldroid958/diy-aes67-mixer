param(
    [Parameter(Mandatory)][ValidateRange(1, 2147483647)][int]$Pr,
    [ValidateRange(1, 35791394)][int]$TimeoutMinutes = 120
)

$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')
$null = New-Item -ItemType Directory -Force -Path build
$log = Join-Path $PWD "build/ci-$Pr-$PID.log"
$elapsed = [Diagnostics.Stopwatch]::StartNew()
$deadline = 60 * $TimeoutMinutes

while ($elapsed.Elapsed.TotalSeconds -lt $deadline) {
    $start = $elapsed.Elapsed.TotalSeconds
    Add-Content $log (Get-Date -Format o)
    $raw = gh pr checks $Pr --json name,workflow,state,bucket,link 2>> $log
    $code = $LASTEXITCODE
    Add-Content $log ($raw -join "`n")
    try {
        $checks = ($raw -join "`n") | ConvertFrom-Json
    } catch {
        throw "Invalid gh response. See $log"
    }
    if (!$checks -or $code -notin 0,1,8) {
        throw "Cannot read PR #$Pr checks (gh exit $code). See $log"
    }
    $issues = @($checks | Where-Object {
        $_.bucket -notin 'pass','pending','skipping' -or $_.state -in 'ACTION_REQUIRED','STALE'
    })
    if ($issues.Count -or $code -eq 1) {
        Write-Output "PR #$Pr needs investigation. See $log"
        $issues | ForEach-Object { "$($_.workflow) $($_.name) $($_.state) $($_.link)" }
        exit 1
    }
    if ($code -eq 0 -and $checks.bucket -notcontains 'pending') {
        Write-Output "PR #$Pr checks complete. See $log"
        $checks | Where-Object bucket -eq skipping | ForEach-Object { "Skipped $($_.name)" }
        exit 0
    }
    $interval = if ($start -lt 180) { 60 } else { 180 }
    $next = [Math]::Min([double]$deadline, $start + $interval)
    $delay = $next - $elapsed.Elapsed.TotalSeconds
    if ($delay -gt 0) { Start-Sleep -Milliseconds ([Math]::Ceiling(1000 * $delay)) }
}
Write-Output "PR #$Pr timed out after $TimeoutMinutes minutes. See $log"
exit 124
