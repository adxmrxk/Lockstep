# Does the link die because of REVERSE, or because the motors are running at
# all? Same ultrasonic query in four conditions; the only difference is what
# the motors are doing.
#
# THE CAR WILL MOVE in phases B and D. Put it on the floor with space.

$ErrorActionPreference = "Stop"

$client = New-Object System.Net.Sockets.TcpClient
$iar = $client.BeginConnect("192.168.4.1", 100, $null, $null)
if (-not $iar.AsyncWaitHandle.WaitOne(3000)) { Write-Output "CONNECT TIMEOUT"; exit }
$client.EndConnect($iar)
$stream = $client.GetStream()
$stream.ReadTimeout = 120
$sw = [System.Diagnostics.Stopwatch]::StartNew()
$acc = ""
Write-Output "connected`n"

function Raw-Send([string]$t) {
    $b = [System.Text.Encoding]::ASCII.GetBytes($t)
    $script:stream.Write($b, 0, $b.Length); $script:stream.Flush()
}

# Read frames until a non-heartbeat arrives, answering heartbeats on the way.
# Returns the reply text, or "" on timeout.
function Await-Reply([int]$TimeoutMs) {
    $limit = $script:sw.ElapsedMilliseconds + $TimeoutMs
    $buf = New-Object byte[] 512
    while ($script:sw.ElapsedMilliseconds -lt $limit) {
        while ($script:acc -match "\{[^}]*\}") {
            $f = $Matches[0]
            $script:acc = $script:acc.Substring($script:acc.IndexOf($f) + $f.Length)
            if ($f -eq "{Heartbeat}") { Raw-Send "{Heartbeat}" }
            else { return $f }
        }
        try {
            $n = $script:stream.Read($buf, 0, 512)
            if ($n -gt 0) { $script:acc += [System.Text.Encoding]::ASCII.GetString($buf, 0, $n) }
        } catch { }
    }
    return ""
}

function Query-Range([string]$Tag) {
    $t = $script:sw.ElapsedMilliseconds
    Raw-Send '{"H":"ls","N":21,"D1":2}'
    $r = Await-Reply 1500
    $took = $script:sw.ElapsedMilliseconds - $t
    if ($r -eq "") { $r = "TIMEOUT" }
    Write-Output ("    {0,-12} {1,5} ms   {2}" -f $Tag, $took, $r)
}

function Phase([string]$Name, [string]$Cmd) {
    Write-Output ""
    Write-Output "--- $Name ---"
    if ($Cmd -ne "") {
        Raw-Send $Cmd
        $a = Await-Reply 1500
        if ($a -eq "") { $a = "TIMEOUT" }
        Write-Output ("    motor cmd sent: $Cmd  ->  $a")
    }
    for ($i = 1; $i -le 5; $i++) { Query-Range ("range #" + $i) }
}

Phase "A. STOPPED (baseline)"      '{"H":"ls","N":100}'
Phase "B. FORWARD both motors"     '{"H":"ls","N":3,"D1":3,"D2":110}'
Phase "C. STOPPED again"           '{"H":"ls","N":100}'
Phase "D. SPIN (one motor REVERSE)" '{"H":"ls","N":1,"D1":2,"D2":130,"D3":0}'
Phase "E. STOPPED, recovery check" '{"H":"ls","N":100}'

Raw-Send '{"H":"ls","N":100}'
$client.Close()
Write-Output "`ndone -- car stopped."
