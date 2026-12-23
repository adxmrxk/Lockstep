# Does the car respond to US, or is it just talking on a timer?
# Test A sends NOTHING. If {Heartbeat} still arrives, it is unsolicited.
# Nothing in this script moves the car.

function Listen-Cmd {
    param([string]$Label, [string]$Payload, [int]$ListenMs = 4000)

    Write-Output ""
    Write-Output "--- $Label ---"
    if ($Payload -eq "") {
        Write-Output "    sending: (NOTHING -- baseline)"
    } else {
        Write-Output ("    sending: " + ($Payload -replace "`r","\r" -replace "`n","\n"))
    }

    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $iar = $client.BeginConnect("192.168.4.1", 100, $null, $null)
        if (-not $iar.AsyncWaitHandle.WaitOne(3000)) {
            Write-Output "    CONNECT TIMEOUT"; return
        }
        $client.EndConnect($iar)
    } catch {
        Write-Output ("    CONNECT FAILED: " + $_.Exception.Message); return
    }

    $stream = $client.GetStream()
    $sw = [System.Diagnostics.Stopwatch]::StartNew()

    if ($Payload -ne "") {
        $bytes = [System.Text.Encoding]::ASCII.GetBytes($Payload)
        $stream.Write($bytes, 0, $bytes.Length)
        $stream.Flush()
        Write-Output ("    [{0,5} ms] sent {1} bytes" -f $sw.ElapsedMilliseconds, $bytes.Length)
    }

    $buf = New-Object byte[] 1024
    $stream.ReadTimeout = 300
    $total = 0
    while ($sw.ElapsedMilliseconds -lt $ListenMs) {
        try {
            $n = $stream.Read($buf, 0, 1024)
            if ($n -le 0) { break }
            $total += $n
            $chunk = ""
            for ($i = 0; $i -lt $n; $i++) {
                $b = $buf[$i]
                if ($b -ge 32 -and $b -le 126) { $chunk += [char]$b } else { $chunk += ("<{0:x2}>" -f $b) }
            }
            Write-Output ("    [{0,5} ms] recv {1,3} : {2}" -f $sw.ElapsedMilliseconds, $n, $chunk)
        } catch {
            # read timeout, keep listening
        }
    }
    $client.Close()
    if ($total -eq 0) { Write-Output "    (silence for the whole window)" }
}

Listen-Cmd "A. BASELINE - send nothing"  ""                              5000
Listen-Cmd "B. ultrasonic + CRLF"        "{`"N`":21,`"D1`":2}`r`n"       4000
Listen-Cmd "C. ultrasonic + H + CRLF"    "{`"H`":`"ls`",`"N`":21,`"D1`":2}`r`n" 4000
Listen-Cmd "D. stop, long listen"        '{"N":100}'                     6000
