# Offline tests. Run in a fresh PowerShell process, without GitHub credentials.
$ErrorActionPreference = 'Stop'

function gh {
    $clock.Times += $clock.Seconds
    # Model one second of request latency. Poll intervals include this time.
    Set-Variable -Scope 1 -Name start -Value $clock.Seconds
    $clock.Seconds += 1
    Set-Variable -Scope 1 -Name elapsed -Value $clock
    if ($clock.Seconds -lt $finish) {
        $global:LASTEXITCODE = 8
        '[{"bucket":"pending","name":"waiting"}]'
    } else {
        $global:LASTEXITCODE = $result
        $json
    }
}

function Start-Sleep([int]$Milliseconds) {
    $clock.Seconds += $Milliseconds / 1000
}

function Test-Watch($finish, $result, $json, $minutes, $expected, $expectedTimes) {
    $clock = [pscustomobject]@{Seconds = 0; Times = @()}
    $clock | Add-Member ScriptProperty Elapsed { [TimeSpan]::FromSeconds($this.Seconds) }
    $out = & "$PSScriptRoot/watch-ci.ps1" -Pr 75375 -TimeoutMinutes $minutes
    if ($LASTEXITCODE -ne $expected -or ($clock.Times -join ',') -ne $expectedTimes) {
        throw "Unexpected watcher exit $LASTEXITCODE at $($clock.Times). $out"
    }
    if ($expected -eq 124 -and $clock.Seconds -ne 60 * $minutes) {
        throw "Watcher missed its deadline"
    }
    "PASS exit=$expected times=$expectedTimes"
}

Test-Watch 540 0 '[{"bucket":"pass","state":"SUCCESS"}]' 15 0 '0,60,120,180,360,540'
Test-Watch 60 1 '[{"bucket":"fail","state":"FAILURE"}]' 10 1 '0,60'
Test-Watch 0 8 '[{"bucket":"pending","state":"ACTION_REQUIRED"}]' 10 1 '0'
Test-Watch 0 0 '[{"bucket":"cancel","state":"CANCELLED"}]' 10 1 '0'
Test-Watch 540 0 '[]' 4 124 '0,60,120,180'
exit 0
