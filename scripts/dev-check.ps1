$ErrorActionPreference = "Stop"

Write-Host "MOSAIC dev check (scaffold)"
if (Test-Path ".venv\Scripts\Activate.ps1") {
  . .\.venv\Scripts\Activate.ps1
}

if (Get-Command python -ErrorAction SilentlyContinue) {
  python --version
} else {
  Write-Host "python not found on PATH"
}

if (Get-Command npm -ErrorAction SilentlyContinue) {
  npm --version
}

Write-Host "No implementation tests are defined yet (architecture phase)."
