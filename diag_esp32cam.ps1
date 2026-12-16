$ErrorActionPreference = 'Continue'
$out = Join-Path $PSScriptRoot 'diag_result.txt'
"=== DIAG $(Get-Date) ===" | Out-File $out -Encoding utf8

"--- forcing connect to ESP32-CAM ---" | Out-File $out -Append
netsh wlan connect name="ESP32-CAM" | Out-File $out -Append
Start-Sleep -Seconds 6

"--- ipconfig (before) ---" | Out-File $out -Append
ipconfig | Out-File $out -Append
"--- wlan (before) ---" | Out-File $out -Append
netsh wlan show interfaces | Out-File $out -Append

# Open COM8 (this resets the ESP32 via auto-reset circuit; AP comes back in ~3s)
"--- opening COM8 serial (ESP32 will reset) ---" | Out-File $out -Append
$sp = $null
try {
  $sp = New-Object System.IO.Ports.SerialPort 'COM8',115200,'None',8,'one'
  $sp.ReadTimeout = 400
  $sp.Open()
} catch {
  "SERIAL OPEN FAILED: $_" | Out-File $out -Append
  ipconfig | Out-File $out -Append
  exit 1
}

# Collect boot log for 12s
$buf = ''
$sw = [Diagnostics.Stopwatch]::StartNew()
while ($sw.Elapsed.TotalSeconds -lt 12) {
  try { $buf += $sp.ReadExisting() } catch {}
  Start-Sleep -Milliseconds 200
}
"--- serial boot ---`n$buf" | Out-File $out -Append

# Network tests loop; re-issue connect if Windows roamed to iPhone
"--- network tests ---" | Out-File $out -Append
foreach ($i in 1..15) {
  "=== attempt $i $(Get-Date -Format HH:mm:ss) ===" | Out-File $out -Append
  $if = netsh wlan show interfaces | Out-String
  ($if | Select-String 'SSID|State') | Out-File $out -Append
  if ($if -notmatch 'SSID\s*:\s*ESP32-CAM') {
    "reconnecting to ESP32-CAM..." | Out-File $out -Append
    netsh wlan connect name="ESP32-CAM" | Out-File $out -Append
    Start-Sleep -Seconds 3
  }
  ping -n 1 -w 1500 192.168.4.1 | Select-String 'Reply|timed out|TTL' | Out-File $out -Append
  curl.exe -s -o NUL -w "curl / -> HTTP %{http_code} (%{time_total}s)`n" --max-time 5 http://192.168.4.1/ | Out-File $out -Append
  try { $buf2 = $sp.ReadExisting(); if ($buf2) { "SERIAL: $buf2" | Out-File $out -Append } } catch {}
  Start-Sleep -Seconds 2
}

# Final serial drain for crash logs
$buf3 = ''
$sw.Restart()
while ($sw.Elapsed.TotalSeconds -lt 10) {
  try { $buf3 += $sp.ReadExisting() } catch {}
  Start-Sleep -Milliseconds 200
}
"--- serial tail ---`n$buf3" | Out-File $out -Append
$sp.Close()
"=== DONE ===" | Out-File $out -Append
Write-Host "Done. Result saved to $out"
