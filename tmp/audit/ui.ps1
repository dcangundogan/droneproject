param(
  [string]$Out = "",
  [string]$Keys = "",
  [int]$X = -1, [int]$Y = -1,
  [string]$Action = "none",
  [int]$X2 = 0, [int]$Y2 = 0,
  [int]$Wheel = 0,
  [int]$WaitMs = 900,
  [switch]$Focus
)
Add-Type -AssemblyName System.Windows.Forms, System.Drawing
Add-Type @"
using System;using System.Runtime.InteropServices;using System.Text;
public class U {
 [DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
 [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
 [DllImport("user32.dll")] public static extern bool BringWindowToTop(IntPtr h);
 [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h,int c);
 [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, IntPtr p);
 [DllImport("user32.dll")] public static extern bool AttachThreadInput(uint a,uint b,bool f);
 [DllImport("kernel32.dll")] public static extern uint GetCurrentThreadId();
 [DllImport("user32.dll")] public static extern bool GetClientRect(IntPtr h, out RECT r);
 [DllImport("user32.dll")] public static extern bool ClientToScreen(IntPtr h, ref POINT p);
 [DllImport("user32.dll")] public static extern bool SetCursorPos(int x,int y);
 [DllImport("user32.dll")] public static extern void mouse_event(uint f,int dx,int dy,int d,IntPtr e);
 [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L,T,R,B; }
 [StructLayout(LayoutKind.Sequential)] public struct POINT { public int X,Y; }
}
"@
$p = Get-Process drone-view -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
if (-not $p) { Write-Output "ERROR: no drone-view window"; exit 1 }
$h = $p.MainWindowHandle
$fg = [U]::GetForegroundWindow()
if ($fg -ne $h) {
  $tid = [U]::GetWindowThreadProcessId($fg,[IntPtr]::Zero); $cur=[U]::GetCurrentThreadId()
  [void][U]::AttachThreadInput($cur,$tid,$true)
  [void][U]::ShowWindow($h,9); [void][U]::BringWindowToTop($h); [void][U]::SetForegroundWindow($h)
  [void][U]::AttachThreadInput($cur,$tid,$false)
  Start-Sleep -Milliseconds 700
}
if ([U]::GetForegroundWindow() -ne $h) { Write-Output "ERROR: cannot focus drone-view"; exit 2 }
$cr = New-Object U+RECT; [void][U]::GetClientRect($h,[ref]$cr)
$org = New-Object U+POINT; $org.X=0; $org.Y=0; [void][U]::ClientToScreen($h,[ref]$org)
$cw = $cr.R - $cr.L; $ch = $cr.B - $cr.T
Write-Output "client ${cw}x${ch} origin $($org.X),$($org.Y)"
if ($Keys) { [System.Windows.Forms.SendKeys]::SendWait($Keys); Start-Sleep -Milliseconds $WaitMs }
if ($Action -ne "none" -and $X -ge 0) {
  [void][U]::SetCursorPos($org.X+$X, $org.Y+$Y); Start-Sleep -Milliseconds 200
  switch ($Action) {
    "click"  { [U]::mouse_event(0x0002,0,0,0,[IntPtr]::Zero); Start-Sleep -Milliseconds 90; [U]::mouse_event(0x0004,0,0,0,[IntPtr]::Zero) }
    "rclick" { [U]::mouse_event(0x0008,0,0,0,[IntPtr]::Zero); Start-Sleep -Milliseconds 90; [U]::mouse_event(0x0010,0,0,0,[IntPtr]::Zero) }
    "move"   { }
    "drag"   { [U]::mouse_event(0x0002,0,0,0,[IntPtr]::Zero); Start-Sleep -Milliseconds 150
               for($i=1;$i -le 24;$i++){ [void][U]::SetCursorPos($org.X+$X+[int](($X2-$X)*$i/24), $org.Y+$Y+[int](($Y2-$Y)*$i/24)); Start-Sleep -Milliseconds 25 }
               Start-Sleep -Milliseconds 150; [U]::mouse_event(0x0004,0,0,0,[IntPtr]::Zero) }
    "wheel"  { [U]::mouse_event(0x0800,0,0,$Wheel,[IntPtr]::Zero) }
  }
  Start-Sleep -Milliseconds $WaitMs
}
if ($Out) {
  $bmp = New-Object System.Drawing.Bitmap $cw,$ch
  $g=[System.Drawing.Graphics]::FromImage($bmp); $g.CopyFromScreen($org.X,$org.Y,0,0,$bmp.Size)
  $bmp.Save($Out,[System.Drawing.Imaging.ImageFormat]::Png); $g.Dispose(); $bmp.Dispose()
  Write-Output "captured $Out"
}
