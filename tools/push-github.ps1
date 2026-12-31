# 通过 GitHub Git Data API 推送（绕过被干扰的 git 协议）
#
# 用法：  .\push-github.ps1 "提交说明"
#
# 背景：本机到 github.com 的 443/22 端口对 git 协议连接会被 reset，
#       但 api.github.com 的 REST API 完全可用，所以用 API 建 blob/tree/commit。
#       代价：本地 git 的 commit sha 与远端不同（内容一致），
#            每次推送都基于远端最新 commit 生成新提交。

param([string]$Message = "update")

$ErrorActionPreference = "Stop"
$owner = "WDSJDJD"
$repo  = "stm32h743-bldc-foc"
$root  = Split-Path -Parent $PSScriptRoot
if (-not $root) { $root = "C:\Users\Administrator\Desktop\777\222" }

$api = "https://api.github.com/repos/$owner/$repo"

# ---- 取 token ----
$cred = "protocol=https`nhost=github.com`n`n" | git credential fill 2>&1
$token = $null
foreach ($line in ($cred -split "`r?`n")) {
  if ($line -match '^password=(.+)$') { $token = $Matches[1] }
}
if (-not $token) { throw "无法从凭据管理器取到 GitHub token" }

$hdr = @{
  Authorization = "Bearer $token"
  "User-Agent"  = "dsh-agent"
  Accept        = "application/vnd.github+json"
}

# ---- 取远端最新 commit 与 tree ----
$ref = Invoke-RestMethod -Uri "$api/git/ref/heads/main" -Headers $hdr
$baseSha = $ref.object.sha
$baseCommit = Invoke-RestMethod -Uri "$api/git/commits/$baseSha" -Headers $hdr
$baseTree = $baseCommit.tree.sha
Write-Host "远端当前: $($baseSha.Substring(0,7))"

# ---- 上传所有已跟踪文件（内容未变的 blob 会被 GitHub 去重，不额外占空间）----
Push-Location $root
$files = git ls-files
Pop-Location

$tree = @()
$n = 0
foreach ($f in $files) {
  $n++
  $bytes = [System.IO.File]::ReadAllBytes((Join-Path $root $f))
  $body = @{ content = [Convert]::ToBase64String($bytes); encoding = "base64" } | ConvertTo-Json -Compress
  try {
    $r = Invoke-RestMethod -Uri "$api/git/blobs" -Method Post -Headers $hdr -Body $body -ContentType "application/json" -TimeoutSec 30
    $tree += @{ path = $f; mode = "100644"; type = "blob"; sha = $r.sha }
  } catch {
    Write-Host "  [失败] $f : $($_.Exception.Message)" -ForegroundColor Red
  }
}
Write-Host "上传 $($tree.Count)/$($files.Count) 个文件"

# ---- 建 tree / commit / 更新 ref ----
$tb = @{ base_tree = $baseTree; tree = $tree } | ConvertTo-Json -Depth 10 -Compress
$tr = Invoke-RestMethod -Uri "$api/git/trees" -Method Post -Headers $hdr -Body $tb -ContentType "application/json" -TimeoutSec 60

# message 必须显式转 UTF-8 字节，否则中文会变 ????
$cb = @{ message = $Message; tree = $tr.sha; parents = @($baseSha) } | ConvertTo-Json -Compress
$cm = Invoke-RestMethod -Uri "$api/git/commits" -Method Post -Headers $hdr `
        -Body ([System.Text.Encoding]::UTF8.GetBytes($cb)) `
        -ContentType "application/json; charset=utf-8" -TimeoutSec 30

$rb = @{ sha = $cm.sha; force = $true } | ConvertTo-Json -Compress
$null = Invoke-RestMethod -Uri "$api/git/refs/heads/main" -Method Patch -Headers $hdr -Body $rb -ContentType "application/json" -TimeoutSec 20

Write-Host "推送完成: $($cm.sha.Substring(0,7))" -ForegroundColor Green
Write-Host "https://github.com/$owner/$repo"
