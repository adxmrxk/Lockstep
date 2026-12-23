# Raw probe: send a command, dump every byte the car sends back.
# Ultrasonic and heartbeat only -- nothing here moves the car.

function Try-Cmd {
    param([string]$Label, [string]$Payload)

    Write-Output ""
    Write-Output "--- $Label ---"
    Write-Output ("    sending: " + ($Payload -replace "`n","\n"))

    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $iar = $client.BeginConnect("192.168.4.1", 100, $null, $null)
        if (-not $iar.AsyncWaitHandle.WaitOne(3000)) {
            Write-Output "    CONNECT TIMEOUT"
            return
        }
        $client.EndConnect($iar)
    } catch {
        Write-Output ("    CONNECT FAILED: " + $_.Exception.Message)
        return
    }

    $stream = $client.GetStream()
    $bytes = [System.Text.Encoding]::ASCII.GetBytes($Payload)
    $stream.Write($bytes, 0, $bytes.Length)
    $stream.Flush()

    $buf = New-Object byte[] 1024
    $got = New-Object System.Collections.Generic.List[byte]
    $deadline = (Get-Date).AddMilliseconds(2500)
    $stream.ReadTimeout = 400
    while ((Get-Date) -lt $deadline) {
        try {
            $n = $stream.Read($buf, 0, 1024)
            if ($n -le 0) { break }
            for ($i = 0; $i -lt $n; $i++) { $got.Add($buf[$i]) }
        } catch {
            # read timeout; keep waiting until the deadline
        }
    }
    $client.Close()

    if ($got.Count -eq 0) {
        Write-Output "    REPLY: (nothing, 2.5s)"
    } else {
        $arr = $got.ToArray()
        $hex = ($arr | ForEach-Object { "{0:x2}" -f $_ }) -join " "
        $txt = ($arr | ForEach-Object {
            if ($_ -ge 32 -and $_ -le 126) { [char]$_ } else { "." }
        }) -join ""
        Write-Output ("    REPLY " + $arr.Length + " bytes")
        Write-Output ("      hex: " + $hex)
        Write-Output ("      txt: " + $txt)
    }
}

Try-Cmd "1. ultrasonic, bare"    '{"N":21,"D1":2}'
Try-Cmd "2. ultrasonic, newline" "{`"N`":21,`"D1`":2}`n"
Try-Cmd "3. ultrasonic, H field" '{"H":"ls","N":21,"D1":2}'
Try-Cmd "4. heartbeat, H field"  '{"H":"ls","N":110}'
Try-Cmd "5. heartbeat, bare"     '{"N":110}'
