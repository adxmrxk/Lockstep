# Speak the protocol properly: answer every {Heartbeat} with {Heartbeat},
# then ask for an ultrasonic reading. The car will NOT move.

$client = New-Object System.Net.Sockets.TcpClient
try {
    $iar = $client.BeginConnect("192.168.4.1", 100, $null, $null)
    if (-not $iar.AsyncWaitHandle.WaitOne(3000)) { Write-Output "CONNECT TIMEOUT"; exit }
    $client.EndConnect($iar)
} catch {
    Write-Output ("CONNECT FAILED: " + $_.Exception.Message); exit
}
Write-Output "connected to 192.168.4.1:100"
Write-Output ""

$stream = $client.GetStream()
$stream.ReadTimeout = 150
$sw = [System.Diagnostics.Stopwatch]::StartNew()

function Send-Frame {
    param($Stream, $Sw, [string]$Text)
    $b = [System.Text.Encoding]::ASCII.GetBytes($Text)
    $Stream.Write($b, 0, $b.Length)
    $Stream.Flush()
    Write-Output ("[{0,6} ms]  -> {1}" -f $Sw.ElapsedMilliseconds, $Text)
}

$buf = New-Object byte[] 1024
$acc = ""
$sent3000 = $false
$sent6000 = $false
$sent9000 = $false

while ($sw.ElapsedMilliseconds -lt 12000) {
    try {
        $n = $stream.Read($buf, 0, 1024)
        if ($n -gt 0) {
            $acc += [System.Text.Encoding]::ASCII.GetString($buf, 0, $n)
        }
    } catch {
        # read timeout -- expected, keep going
    }

    # Pull out every complete {...} frame.
    while ($acc.Contains("}")) {
        $end = $acc.IndexOf("}")
        $start = $acc.IndexOf("{")
        if ($start -lt 0 -or $start -gt $end) { $acc = $acc.Substring($end + 1); continue }
        $frame = $acc.Substring($start, $end - $start + 1)
        $acc = $acc.Substring($end + 1)

        Write-Output ("[{0,6} ms]  <- {1}" -f $sw.ElapsedMilliseconds, $frame)

        if ($frame -eq "{Heartbeat}") {
            Send-Frame $stream $sw "{Heartbeat}"
        }
    }

    $ms = $sw.ElapsedMilliseconds
    if (-not $sent3000 -and $ms -ge 3000) {
        $sent3000 = $true
        Send-Frame $stream $sw '{"N":21,"D1":2}'
    }
    if (-not $sent6000 -and $ms -ge 6000) {
        $sent6000 = $true
        Send-Frame $stream $sw '{"H":"ls","N":21,"D1":2}'
    }
    if (-not $sent9000 -and $ms -ge 9000) {
        $sent9000 = $true
        Send-Frame $stream $sw '{"N":100}'
    }
}

$client.Close()
Write-Output ""
Write-Output "done."
