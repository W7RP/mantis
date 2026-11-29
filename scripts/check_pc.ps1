# Read-only report of this PC. Changes nothing.
$os = Get-CimInstance Win32_OperatingSystem
"OS:        $($os.Caption) build $($os.BuildNumber)"
"RAM (GB):  {0:N1}" -f ($os.TotalVisibleMemorySize / 1MB)
"GPU:       " + ((Get-CimInstance Win32_VideoController).Name -join ", ")
Get-PSDrive -PSProvider FileSystem | Where-Object Free |
  ForEach-Object { "Drive {0}: {1:N0} GB free" -f $_.Name, ($_.Free / 1GB) }

"--- WSL"
if (Get-Command wsl.exe -ErrorAction SilentlyContinue) { wsl.exe -l -v } else { "wsl.exe not found" }

"--- Vivado installs"
$roots = "C:\Xilinx", "C:\AMD", "C:\AMDDesignTools" | Where-Object { Test-Path $_ }
$found = $roots | ForEach-Object {
  Get-ChildItem $_ -Recurse -Depth 4 -Filter vivado.bat -ErrorAction SilentlyContinue
}
if ($found) { $found.FullName } else { "none found in the usual folders" }
