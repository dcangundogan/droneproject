param([string]$Tag = "gpu")
$items = @{ "overview"=70; "swarm"=88; "drones"=105; "mission"=122; "telemetry"=139; "events"=156 }
foreach ($k in @("overview","swarm","drones","mission","telemetry","events")) {
  & "$PWD\tmp\audit\ui.ps1" -X 90 -Y 46 -Action click -WaitMs 500 | Out-Null
  & "$PWD\tmp\audit\ui.ps1" -X 60 -Y $items[$k] -Action click -WaitMs 800 -Out "$PWD\tmp\audit\sec-$Tag-$k.png"
}
