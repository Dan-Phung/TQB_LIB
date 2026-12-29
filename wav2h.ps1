<#
  Chuyen doi file WAV (16kHz, 16-bit, Mono PCM) thanh keep_silence.h cho ESP32-S3
  Cach dung trong PowerShell:
    .\wav2h.ps1 -InputWav "duong_dan\den\file.wav"
#>
param(
  [Parameter(Mandatory=$true)]
  [string]$InputWav,
  [string]$OutputHeader = "$PSScriptRoot\keep_silence.h"
)

if (-not (Test-Path $InputWav)) {
  Write-Error "Khong tim thay file: $InputWav"
  exit 1
}

$bytes = [System.IO.File]::ReadAllBytes((Resolve-Path $InputWav))
if ([System.Text.Encoding]::ASCII.GetString($bytes, 0, 4) -ne "RIFF" -or
    [System.Text.Encoding]::ASCII.GetString($bytes, 8, 4) -ne "WAVE") {
  Write-Error "File khong phai dinh dang WAV hop le."
  exit 1
}

$pos = 12
$channels = 0; $sampleRate = 0; $bitsPerSample = 0; $audioFormat = 0
$dataOffset = -1; $dataSize = 0

while ($pos + 8 -le $bytes.Length) {
  $chunkId = [System.Text.Encoding]::ASCII.GetString($bytes, $pos, 4)
  $chunkSize = [BitConverter]::ToInt32($bytes, $pos + 4)
  if ($chunkId -eq "fmt ") {
    $audioFormat   = [BitConverter]::ToInt16($bytes, $pos + 8)
    $channels      = [BitConverter]::ToInt16($bytes, $pos + 10)
    $sampleRate    = [BitConverter]::ToInt32($bytes, $pos + 12)
    $bitsPerSample = [BitConverter]::ToInt16($bytes, $pos + 22)
  } elseif ($chunkId -eq "data") {
    $dataOffset = $pos + 8
    $dataSize = $chunkSize
    break
  }
  $pos += 8 + $chunkSize + ($chunkSize % 2)
}

if ($dataOffset -lt 0 -or $audioFormat -ne 1 -or $bitsPerSample -ne 16) {
  Write-Error "Chi ho tro WAV PCM 16-bit khong nen (format=$audioFormat, bits=$bitsPerSample)."
  exit 1
}
if ($sampleRate -ne 16000 -or $channels -ne 1) {
  Write-Warning "Khuyen nghi WAV 16000 Hz Mono (hien tai: $sampleRate Hz, $channels kenh). Am thanh co the bi nhanh/cham."
}

$sampleCount = [Math]::Floor($dataSize / 2)
$sb = [System.Text.StringBuilder]::new()
[void]$sb.AppendLine("#pragma once")
[void]$sb.AppendLine("#include <stdint.h>")
[void]$sb.AppendLine("#include <stddef.h>")
[void]$sb.AppendLine("#include <pgmspace.h>")
[void]$sb.AppendLine("")
[void]$sb.AppendLine("const size_t keep_silence_len = $sampleCount;")
[void]$sb.AppendLine("const int16_t keep_silence_pcm[$sampleCount] PROGMEM = {")

for ($i = 0; $i -lt $sampleCount; $i++) {
  $val = [BitConverter]::ToInt16($bytes, $dataOffset + $i * 2)
  if ($i % 16 -eq 0) { [void]$sb.Append("  ") }
  [void]$sb.Append($val)
  if ($i -lt $sampleCount - 1) { [void]$sb.Append(", ") }
  if (($i + 1) % 16 -eq 0 -or $i -eq $sampleCount - 1) { [void]$sb.AppendLine("") }
}

[void]$sb.AppendLine("};")
[System.IO.File]::WriteAllText($OutputHeader, $sb.ToString(), [System.Text.Encoding]::UTF8)
Write-Host "Da tao thanh cong: $OutputHeader ($sampleCount mau, $sampleRate Hz, $channels kenh)"
