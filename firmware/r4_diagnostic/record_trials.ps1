param([string]$Port, [string]$OutputDirectory = '.', [switch]$SkipCalibration)
$ErrorActionPreference = 'Stop'
if (!$Port) {
    $ports = @([IO.Ports.SerialPort]::GetPortNames())
    if ($ports.Count -ne 1) { throw "Specify -Port COMx. Detected: $($ports -join ', ')" }
    $Port = $ports[0]
}
$folder = Join-Path $OutputDirectory ("r4-" + [DateTime]::Now.ToString('yyyyMMdd-HHmmss-fff'))
$folder = (New-Item -ItemType Directory -Path $folder).FullName
$serial = [IO.Ports.SerialPort]::new($Port, 115200)
$serial.ReadTimeout = 20000
$serial.ReadBufferSize = 65536
$serial.NewLine = [string][char]10
$header = 'label,emg_us,a0_V,mav50_mV,angle_us,raw_deg,angle_status'
function Confirm-AnglePose([string]$Command, [string]$Prompt) {
    $null = Read-Host $Prompt
    $serial.DiscardInBuffer()
    $serial.WriteLine($Command)
    $deadline = [DateTime]::UtcNow.AddSeconds(20)
    while ([DateTime]::UtcNow -lt $deadline) {
        $reply = $serial.ReadLine().TrimEnd([char]13)
        if ($reply.StartsWith("#OK $Command ")) { Write-Host $reply; return }
        if ($reply.StartsWith('#ERROR')) { throw "$Command failed: $reply" }
    }
    throw "No response to $Command"
}
try {
    $serial.Open()
    Start-Sleep -Seconds 2
    if (!$SkipCalibration) {
        Confirm-AnglePose 'ZERO' 'Hold the elbow straight, then press Enter'
        Confirm-AnglePose 'BEND' 'Bend about 20-40 degrees, hold, then press Enter'
    }
    foreach ($trial in 'REST','WIRE','HOLD','FLEX') {
        $null = Read-Host "Prepare for $trial (10 seconds), then press Enter"
        $serial.DiscardInBuffer()
        $serial.WriteLine($trial)
        $file = Join-Path $folder "$trial.csv"
        $writer = [IO.StreamWriter]::new("$file.partial", $false, [Text.Encoding]::ASCII)
        $begun = $false
        $gotHeader = $false
        $rows = 0
        $deadline = [DateTime]::UtcNow.AddMinutes(2)
        try {
            while ($true) {
                if ([DateTime]::UtcNow -gt $deadline) { throw "Timed out waiting for $trial" }
                $line = $serial.ReadLine().TrimEnd([char]13)
                if ($line.StartsWith('#ERROR')) { throw $line }
                if (!$begun) {
                    if ($line -eq "#BEGIN $trial") { $begun = $true }
                    continue
                }
                if (!$gotHeader) {
                    if ($line -eq "$header,joint_deg") { $columns = 8 }
                    elseif ($line -eq $header -and $SkipCalibration) { $columns = 7 }
                    else { throw "Unexpected CSV header: $line" }
                    $writer.WriteLine($line)
                    $gotHeader = $true
                    continue
                }
                if ($line -match "^#END $trial samples=(\d+) angles=(\d+)$") {
                    if ($rows -eq 0 -or $rows -ne [int]$Matches[1]) { throw "Incomplete CSV ($rows rows)" }
                    break
                }
                if (!$line.StartsWith("$trial,") -or $line.Split(',').Length -ne $columns) { throw "Invalid CSV row: $line" }
                $writer.WriteLine($line)
                $rows++
            }
        } finally {
            $writer.Dispose()
        }
        [IO.File]::Move([IO.Path]::GetFullPath("$file.partial"), [IO.Path]::GetFullPath($file))
        Write-Host "Saved $file ($rows samples)"
    }
} finally {
    $serial.Dispose()
}
