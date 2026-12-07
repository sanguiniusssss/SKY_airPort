# Aircraft UART packet-loss test (one click)
# Usage:
#   powershell -ExecutionPolicy Bypass -File tools/run_loss_test.ps1
#   powershell -ExecutionPolicy Bypass -File tools/run_loss_test.ps1 -NoFlash -Seconds 60 -Hz 100
# Flow: build -> flash/reset -> OpenOCD(gdb:3333) -> simulator -> read stats -> report

param(
    [string]$Port = "COM3",
    [int]$DroneId = 1,
    [int]$Hz = 50,
    [int]$Seconds = 30,
    [switch]$NoFlash
)

$ErrorActionPreference = "Stop"
$Mingw = "D:\Msys2\mingw64\bin"
$env:PATH = "$Mingw;$env:PATH"
$OpenOcd = Join-Path $Mingw "openocd.exe"
$Gdb = Join-Path $Mingw "gdb-multiarch.exe"
$ProjectRoot = Split-Path -Parent $PSScriptRoot
Set-Location $ProjectRoot

# 关闭残留的 OpenOCD, 否则它占着 DAPLink, 烧录会失败
$stale = Get-Process openocd -ErrorAction SilentlyContinue
if ($stale) {
    Write-Host "closing stale openocd process(es)..."
    $stale | Stop-Process -Force
    Start-Sleep -Milliseconds 500
}

function Test-GdbPort {
    try {
        $client = New-Object Net.Sockets.TcpClient
        $client.Connect("127.0.0.1", 3333)
        $client.Close()
        return $true
    } catch {
        return $false
    }
}

$ocd = $null
try {
    Write-Host "== [1/5] build =="
    mingw32-make -j8
    if ($LASTEXITCODE -ne 0) { throw "build failed" }

    if (-not $NoFlash) {
        Write-Host "== [2/5] flash + reset =="
        mingw32-make download_dap
        if ($LASTEXITCODE -ne 0) { throw "flash failed" }
    } else {
        Write-Host "== [2/5] reset (no flash) =="
        & $OpenOcd -f OpenOCD/openocd_dap.cfg -c init -c "reset run" -c shutdown | Out-Host
        if ($LASTEXITCODE -ne 0) { throw "reset failed" }
    }

    Start-Sleep -Milliseconds 500

    Write-Host "== [3/5] start OpenOCD (gdb :3333) =="
    $ocd = Start-Process -FilePath $OpenOcd -ArgumentList "-f","OpenOCD/openocd_dap.cfg" -PassThru -WindowStyle Hidden
    $ready = $false
    for ($i = 0; $i -lt 25; $i++) {
        Start-Sleep -Milliseconds 200
        if (Test-GdbPort) { $ready = $true; break }
    }
    if (-not $ready) { throw "OpenOCD gdb server not listening on 3333" }

    # 等 MCU 完成初始化/链路注册, 避免把启动帧算成丢包
    Start-Sleep -Milliseconds 1000

    Write-Host "== [4/5] simulator: $Port, ${Hz}Hz, ${Seconds}s =="
    $simOut = & py -3 tools/aircraft_sim.py --port $Port --drone-id $DroneId --mv 12500 --hz $Hz --duration $Seconds 2>&1
    $simOut | ForEach-Object { Write-Host $_ }
    if ($LASTEXITCODE -ne 0) { throw "simulator failed" }

    $simText = $simOut -join "`n"
    $m = [regex]::Match($simText, "sent=(\d+)")
    if (-not $m.Success) { throw "sent not found in simulator output" }
    $sent = [int]$m.Groups[1].Value

    Write-Host "== [5/5] read stats =="
    $oldEap = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    $gdbOut = & $Gdb -batch build/basic_framework.elf -ex "target extended-remote localhost:3333" -ex "monitor halt" -ex "p g_link_instances[0].stats" -ex "monitor resume" -ex "detach" 2>&1
    $gdbExit = $LASTEXITCODE
    $ErrorActionPreference = $oldEap
    $gdbOut | ForEach-Object { Write-Host $_ }

    $gdbText = $gdbOut -join "`n"
    $mg = [regex]::Match($gdbText, "rx_ok_cnt = (\d+), parse_fail_cnt = (\d+)")
    if (-not $mg.Success) { throw "stats not parsed from gdb output" }
    $rx = [int]$mg.Groups[1].Value
    $pf = [int]$mg.Groups[2].Value

    $loss = 0.0
    if ($sent -gt 0) { $loss = (($sent - $rx) / [double]$sent) * 100.0 }

    Write-Host ""
    Write-Host "================ RESULT ================"
    Write-Host ("port        : {0} (drone {1})" -f $Port, $DroneId)
    Write-Host ("sent        : {0}" -f $sent)
    Write-Host ("received    : {0}" -f $rx)
    Write-Host ("parse_fail  : {0}" -f $pf)
    Write-Host ("loss        : {0:N2}%" -f $loss)
    if ($pf -gt 0) {
        Write-Host "note: parse_fail > 0 -> CRC/frame errors (wiring/interference)"
    } elseif ($loss -gt 5.0) {
        Write-Host "note: large loss with parse_fail=0 -> check framing/CDC bursts"
    } elseif ($loss -gt 0.0) {
        Write-Host "note: minor loss (startup/first frames or CDC timing)"
    } else {
        Write-Host "link OK, no loss"
    }
    Write-Host "========================================"
} finally {
    if ($ocd -and -not $ocd.HasExited) {
        Stop-Process -Id $ocd.Id -Force -ErrorAction SilentlyContinue
    }
}
