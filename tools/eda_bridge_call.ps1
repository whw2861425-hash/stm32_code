param([Parameter(Mandatory=$true)][string]$CodePath,[string]$OutputPath)
$ErrorActionPreference='Stop'
$edaWindows=Invoke-RestMethod 'http://127.0.0.1:49620/eda-windows' -TimeoutSec 3
if($edaWindows.count -ne 1){throw 'Expected one EDA window'}
$edaCode=Get-Content -Raw -Encoding UTF8 -LiteralPath $CodePath
$edaPayload=@{windowId=$edaWindows.windows[0].windowId;code=$edaCode}|ConvertTo-Json
$edaResponse=Invoke-RestMethod 'http://127.0.0.1:49620/execute' -Method Post -ContentType 'application/json' -Body $edaPayload -TimeoutSec 40
if($OutputPath){$edaResponse|ConvertTo-Json -Depth 70|Set-Content -Encoding UTF8 -LiteralPath $OutputPath}
if(-not $edaResponse.success){throw ($edaResponse|ConvertTo-Json -Depth 5)}
if($OutputPath){Write-Output ('Saved '+$OutputPath)}else{$edaResponse|ConvertTo-Json -Depth 30}
