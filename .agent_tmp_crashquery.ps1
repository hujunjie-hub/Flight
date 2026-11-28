Write-Output "=== System log: BugCheck / Kernel-Power 41 / EventLog 6008, last 3 days ==="
Get-WinEvent -FilterHashtable @{LogName='System'; Id=41,1001,6008; StartTime=(Get-Date '2026-11-27')} -ErrorAction SilentlyContinue |
  ForEach-Object {
    $msg = ($_.FormatDescription() -replace '\s+',' ')
    if ($msg.Length -gt 300) { $msg = $msg.Substring(0,300) }
    Write-Output ("TIME: " + $_.TimeCreated + "  ID: " + $_.Id + "  SRC: " + $_.ProviderName)
    Write-Output ("MSG: " + $msg)
    Write-Output "---"
  }
Write-Output "=== Minidumps ==="
Get-ChildItem C:\WINDOWS\Minidump -ErrorAction SilentlyContinue | Select-Object Name, LastWriteTime, Length | Format-Table -AutoSize | Out-String -Width 120
