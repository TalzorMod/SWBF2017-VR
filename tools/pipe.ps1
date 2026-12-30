param(
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$CommandParts
)

$cmd = if ($CommandParts -and $CommandParts.Count -gt 0) {
    $CommandParts -join ' '
} else {
    'status'
}

$pipe = New-Object System.IO.Pipes.NamedPipeClientStream('.', 'swbf2vr_control', [System.IO.Pipes.PipeDirection]::InOut)
try {
    $pipe.Connect(5000)
    $writer = New-Object System.IO.StreamWriter($pipe)
    $writer.AutoFlush = $true
    $writer.WriteLine($cmd)
    $reader = New-Object System.IO.StreamReader($pipe)
    $reply = $reader.ReadLine()
    if ($null -ne $reply) {
        Write-Output $reply
    }
} catch {
    Write-Error "Failed to connect to \\.\pipe\swbf2vr_control: $($_.Exception.Message)"
    exit 1
} finally {
    $pipe.Dispose()
}
