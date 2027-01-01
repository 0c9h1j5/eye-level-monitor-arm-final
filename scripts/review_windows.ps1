# From a fresh v1.1.0 checkout. Only project-local environments and caches.
$ErrorActionPreference = "Stop"
Set-Location (Split-Path $PSScriptRoot -Parent)
$env:UV_PROJECT_ENVIRONMENT = "$PWD\.venv"
$env:UV_CACHE_DIR = "$PWD\results\uv-cache"
$env:UV_PYTHON_INSTALL_DIR = "$PWD\results\py"
$env:TEMP = $env:TMP = "$PWD\results\tmp"
$env:MPLCONFIGDIR = "$PWD\results\mpl"
$env:PYTHONUTF8 = "1"
$env:OPENBLAS_NUM_THREADS = "1"
$env:PYTHONPATH = "$PWD\src"
New-Item -ItemType Directory -Force $env:TEMP | Out-Null
if ((Test-Path results/basic) -or (Test-Path results/stand) -or (Test-Path .venv)) {
    throw "Use a fresh project-only checkout. Existing environments and 60-run output folders are preserved."
}
uv sync --python 3.12.14 --frozen
if ($LASTEXITCODE) { throw "uv sync failed" }
$p = "$PWD\.venv\Scripts\python.exe"
uv pip install --python $p -r requirements-review.txt
if ($LASTEXITCODE) { throw "dependency installation failed" }
function Invoke-ArmReview {
    & $p @args
    if ($LASTEXITCODE) { throw "Review failed at $args" }
}
Invoke-ArmReview scripts/review_assets.py
Invoke-ArmReview -m pytest -n 4 -q --durations=10
Invoke-ArmReview scripts/review_calibrate.py
Invoke-ArmReview scripts/review_composite.py --initial
Invoke-ArmReview scripts/review_composite.py
Invoke-ArmReview scripts/review_video.py
Invoke-ArmReview scripts/review_actions.py
Invoke-ArmReview scripts/review_trials.py
Invoke-ArmReview scripts/eval30.py --day13 --jobs 4 --out results/basic
Invoke-ArmReview scripts/eval30.py --day13 --sit-stand --jobs 4 --out results/stand
Invoke-ArmReview scripts/review_verify.py
