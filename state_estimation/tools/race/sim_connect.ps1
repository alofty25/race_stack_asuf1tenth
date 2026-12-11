# Connect the AutoDRIVE simulator to the bridge without manual clicks: fill IP and port, click the
# "Disconnected" toggle. Positions are fractions of the client area (the Unity UI scales with the window).
# Saves and restores the user's cursor position and foreground window.
param([string]$Ip = '127.0.0.1', [int]$Port = 4567, [switch]$ToggleCamera)
Add-Type @'
using System; using System.Runtime.InteropServices;
public class SC {
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int n);
  [DllImport("user32.dll")] public static extern bool IsIconic(IntPtr h);
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  [DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
  [DllImport("user32.dll")] public static extern bool GetClientRect(IntPtr h, out R r);
  [DllImport("user32.dll")] public static extern bool ClientToScreen(IntPtr h, ref PT p);
  [DllImport("user32.dll")] public static extern bool SetCursorPos(int x, int y);
  [DllImport("user32.dll")] public static extern bool GetCursorPos(out PT p);
  [DllImport("user32.dll")] public static extern void mouse_event(uint f, uint dx, uint dy, uint d, IntPtr e);
  [DllImport("user32.dll")] public static extern IntPtr SetThreadDpiAwarenessContext(IntPtr c);
  public struct R { public int L, T, Ri, B; } public struct PT { public int X, Y; } }
'@
# Work in physical pixels: with display scaling (150% here) a DPI-unaware process gets virtualized
# coordinates and the clicks land in the wrong place in the (DPI-aware) Unity window.
[SC]::SetThreadDpiAwarenessContext([IntPtr](-4)) | Out-Null   # PER_MONITOR_AWARE_V2
Add-Type -AssemblyName System.Windows.Forms
$p = Get-Process 'AutoDRIVE Simulator' -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $p) { 'no simulator'; exit 1 }
$h = $p.MainWindowHandle
$prev = [SC]::GetForegroundWindow(); $old = New-Object SC+PT; [SC]::GetCursorPos([ref]$old) | Out-Null
if ([SC]::IsIconic($h)) { [SC]::ShowWindow($h, 9) | Out-Null; Start-Sleep -Milliseconds 800 }
[SC]::SetForegroundWindow($h) | Out-Null; Start-Sleep -Milliseconds 400
$r = New-Object SC+R; [SC]::GetClientRect($h, [ref]$r) | Out-Null
function Click([double]$fx, [double]$fy) {
  $pt = New-Object SC+PT; $pt.X = [int]($r.Ri * $fx); $pt.Y = [int]($r.B * $fy)
  [SC]::ClientToScreen($h, [ref]$pt) | Out-Null
  [SC]::SetCursorPos($pt.X, $pt.Y) | Out-Null; Start-Sleep -Milliseconds 150
  [SC]::mouse_event(0x0002, 0, 0, 0, [IntPtr]::Zero); Start-Sleep -Milliseconds 80
  [SC]::mouse_event(0x0004, 0, 0, 0, [IntPtr]::Zero); Start-Sleep -Milliseconds 250
}
Click 0.100 0.172; [System.Windows.Forms.SendKeys]::SendWait('^a'); [System.Windows.Forms.SendKeys]::SendWait($Ip); Start-Sleep -Milliseconds 200
Click 0.100 0.287; [System.Windows.Forms.SendKeys]::SendWait('^a'); [System.Windows.Forms.SendKeys]::SendWait("$Port"); Start-Sleep -Milliseconds 200
if ($ToggleCamera) { Click 0.0395 0.564 } else { Click 0.0395 0.380 }
Start-Sleep -Milliseconds 300
[SC]::SetCursorPos($old.X, $old.Y) | Out-Null; [SC]::SetForegroundWindow($prev) | Out-Null
"clicked connect ($Ip`:$Port), client $($r.Ri)x$($r.B)"
