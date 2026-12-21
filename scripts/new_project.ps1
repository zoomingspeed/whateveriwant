[CmdletBinding()]
param(
    [string]$RepoName,
    [int]$TeamNumber = 7174,
    [string]$DestParent = (Get-Location).Path,
    [string]$TemplateUrl = 'https://github.com/team7174/2027-TEMPLATE.git',
    [string]$Ref,
    [switch]$CleanCompetition,
    [switch]$SkipBuild,
    [switch]$Force
)
$ErrorActionPreference = 'Stop'

function Invoke-Checked {
    param([string]$Program, [string[]]$Arguments)
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Program failed with exit code $LASTEXITCODE" }
}

if (!$RepoName) { $RepoName = (Read-Host 'Repository name').Trim() }
if ($RepoName -notmatch '^[A-Za-z0-9_][A-Za-z0-9_.-]*$' -or $RepoName.EndsWith('.')) {
    throw 'Use a single folder name starting with a letter, digit or underscore.'
}
if (!$PSBoundParameters.ContainsKey('TeamNumber')) {
    $answer = (Read-Host 'Team number [7174]').Trim()
    if ($answer) {
        if ($answer -notmatch '^[0-9]+$') { throw 'Expected a numeric team number.' }
        $TeamNumber = [int]$answer
    }
}
if ($TeamNumber -lt 1) { throw 'Expected a positive team number.' }
if ($Ref -like '-*') { throw 'Invalid Git ref.' }

$parent = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($DestParent)
$dest = Join-Path $parent $RepoName
if (Test-Path -LiteralPath $dest) {
    $item = Get-Item -LiteralPath $dest -Force
    if (!$item.PSIsContainer -or ($item.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
        throw "Expected a directory, not a file or link: $dest"
    }
    if (!$Force -and (Get-ChildItem -LiteralPath $dest -Force)) { throw "Not empty: $dest" }
    if ($PSScriptRoot.StartsWith($dest + '\', [StringComparison]::OrdinalIgnoreCase)) {
        throw 'Cannot replace the running template.'
    }
}

# Stage next to the destination. A failed clone, export or test leaves the previous project intact.
$stage = Join-Path $parent ('.setup-' + [guid]::NewGuid().ToString('N'))
[void][IO.Directory]::CreateDirectory($stage)
try {
    $clone = Join-Path $stage 'template'
    Invoke-Checked git @('clone', '--recurse-submodules', '--', $TemplateUrl, $clone)
    if ($Ref) {
        Invoke-Checked git @('-C', $clone, 'checkout', $Ref)
        Invoke-Checked git @('-C', $clone, 'submodule', 'sync', '--recursive')
        Invoke-Checked git @('-C', $clone, 'submodule', 'update', '--init', '--recursive')
    }
    $prefs = Join-Path $clone '.wpilib\wpilib_preferences.json'
    $settings = Get-Content -LiteralPath $prefs -Raw | ConvertFrom-Json
    $settings.teamNumber = $TeamNumber
    [IO.File]::WriteAllText($prefs, ($settings | ConvertTo-Json -Depth 32) + "`n")

    $project = $clone
    if ($CleanCompetition) {
        $project = Join-Path $stage 'competition'
        # Older refs may predate the exporter. Run the sibling script against the clone.
        $exporter = Join-Path $clone 'scripts\make_competition_repo.py'
        [void][IO.Directory]::CreateDirectory((Split-Path $exporter))
        Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'make_competition_repo.py') -Destination $exporter -Force
        Invoke-Checked python @($exporter, '--dest', $project, '--init-git')
    }
    if (!$SkipBuild) {
        Push-Location -LiteralPath $project
        try { Invoke-Checked '.\gradlew.bat' @('test') } finally { Pop-Location }
    }
    if (Test-Path -LiteralPath $dest) {
        if (!$Force -and (Get-ChildItem -LiteralPath $dest -Force)) { throw "Not empty: $dest" }
        $backup = "$dest.backup-$([guid]::NewGuid().ToString('N'))"
        [IO.Directory]::Move($dest, $backup)
        Write-Host "Previous directory saved at $backup"
    }
    [IO.Directory]::Move($project, $dest)
    Write-Host "Created $dest for Team $TeamNumber"
} finally {
    Remove-Item -LiteralPath $stage -Recurse -Force
}