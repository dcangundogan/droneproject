param([string]$Section = "swarm", [string]$Out = "")
$items = @{ "overview"=70; "swarm"=88; "drones"=105; "mission"=122; "telemetry"=139; "events"=156 }
& "$PWD\tmp\audit\ui.ps1" -X 90 -Y 46 -Action click -WaitMs 500 | Out-Null
& "$PWD\tmp\audit\ui.ps1" -X 60 -Y $items[$Section] -Action click -WaitMs 700 -Out $Out
