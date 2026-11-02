param([Parameter(Mandatory=$true)][string]$CodePath,[Parameter(Mandatory=$true)][string]$OutputPath)
$ErrorActionPreference='Stop'
$bridgeHealth=Invoke-RestMethod 'http://127.0.0.1:49620/health' -NoProxy -TimeoutSec 3
if($bridgeHealth.service -ne 'easyeda-bridge'){throw 'Unexpected bridge identity'}
$edaCode=Get-Content -Raw -Encoding UTF8 -LiteralPath $CodePath
$edaPayload=@{windowId='51c1e665-bada-4562-854e-ee41745879ae';code=$edaCode}|ConvertTo-Json
$edaResponse=Invoke-RestMethod 'http://127.0.0.1:49620/execute' -Method Post -ContentType 'application/json; charset=utf-8' -Body $edaPayload -NoProxy -TimeoutSec 40
$edaResponse|ConvertTo-Json -Depth 90|Set-Content -Encoding UTF8 -LiteralPath $OutputPath
if(-not $edaResponse.success){throw ($edaResponse|ConvertTo-Json -Depth 5)}
Write-Output ('Saved '+$OutputPath)
