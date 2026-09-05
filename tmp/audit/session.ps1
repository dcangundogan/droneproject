param([string]$Backend = "gpu", [int]$Drones = 2000, [string]$Tag = "gpu")
$ErrorActionPreference = "Continue"
$exe = "$PWD\out\build\windows-cuda\Release\drone-view.exe"
$args = "--live --backend $Backend --drones $Drones --quality high --camera orbit --gcs on"
$res = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{CommandLine = "`"$exe`" $args"; CurrentDirectory = "$PWD"}
$procId = $res.ProcessId
Write-Output "launched pid=$procId rc=$($res.ReturnValue)"
$deadline = (Get-Date).AddSeconds(30)
do { Start-Sleep -Milliseconds 500; $p = Get-Process -Id $procId -ErrorAction SilentlyContinue; $p.Refresh() } while ($p -and $p.MainWindowHandle -eq 0 -and (Get-Date) -lt $deadline)
Start-Sleep -Seconds 4
Write-Output "window=$($p.MainWindowHandle)"
