$out = Join-Path $PSScriptRoot 'serial_log.txt'
"=== SERIAL WATCH START $(Get-Date) ===" | Out-File $out -Encoding utf8
$sp = New-Object System.IO.Ports.SerialPort 'COM8',115200,'None',8,'one'
$sp.ReadTimeout = 400
try { $sp.Open() } catch { "OPEN FAILED: $_" | Out-File $out -Append; exit 1 }
$buf = ''
$sw = [Diagnostics.Stopwatch]::StartNew()
# Run for 5 minutes
while ($sw.Elapsed.TotalMinutes -lt 5) {
  try {
    $chunk = $sp.ReadExisting()
    if ($chunk) {
      $buf += $chunk
      while ($buf.Contains("`n")) {
        $idx = $buf.IndexOf("`n")
        $line = $buf.Substring(0, $idx).TrimEnd("`r")
        $buf = $buf.Substring($idx + 1)
        if ($line) { "{0} {1}" -f (Get-Date -Format 'HH:mm:ss.fff'), $line | Out-File $out -Append -Encoding utf8 }
      }
    }
  } catch {}
  Start-Sleep -Milliseconds 100
}
$sp.Close()
"=== WATCH END $(Get-Date) ===" | Out-File $out -Append
