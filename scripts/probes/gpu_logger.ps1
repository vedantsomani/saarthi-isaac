# Append one nvidia-smi sample every N seconds to a CSV until stopped or the watched process exits.
param([string]$Path, [int]$WatchPid = 0, [int]$Interval = 30)
Add-Content -Path $Path -Value "timestamp, memory.used [MiB], temperature.gpu, power.draw [W], clocks.gr [MHz], utilization.gpu [%], pstate, ac_power"
while ($true) {
    if ($WatchPid -and -not (Get-Process -Id $WatchPid -ErrorAction SilentlyContinue)) { break }
    $line = (& nvidia-smi --query-gpu=timestamp,memory.used,temperature.gpu,power.draw,clocks.gr,utilization.gpu,pstate --format=csv,noheader)
    $ac = (Get-CimInstance -Namespace root\wmi -ClassName BatteryStatus -ErrorAction SilentlyContinue | Select-Object -First 1).PowerOnline
    Add-Content -Path $Path -Value "$line, $ac"
    Start-Sleep -Seconds $Interval
}
