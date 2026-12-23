# UT27 field trial from the laptop (target tracking with the controllers built into PX4, optional language model).
#   start: update the Jetson package, set up and self-test when needed, ask for the mode, start UT27 and the recording
#   say:   send a new operator sentence to the language model during a run
#   stop:  end the run and copy it to field_data\ beside this package
#   sync:  only update and self-test the package
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('start', 'stop', 'say', 'sync')]
    [string]$Action
)

# The manifest and the Jetson's answers are UTF-8 (two file names of the package are Chinese); Windows PowerShell
# would read both in the system code page.
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$OutputEncoding = [System.Text.Encoding]::UTF8
$JetsonUser = 'nvidia'
$UsbAddress = '192.168.55.1'
$TailscaleAddress = '100.64.0.1'    # placeholder: the Tailscale address of your Jetson
$HostKey = 'ssh-ed25519 REPLACE_WITH_THE_HOST_KEY_OF_YOUR_JETSON'
$RemoteRoot = '/home/nvidia/ut27_jetson'
$Control = "bash $RemoteRoot/jetson/control.sh"
$PackageRoot = Split-Path -Parent $PSScriptRoot
$DataRoot = Join-Path $PackageRoot 'field_data'
$SshDir = Join-Path $env:USERPROFILE '.ssh'
$KeyFile = Join-Path $SshDir 'jetson_recorder_ed25519'
$KnownHosts = Join-Path $SshDir 'jetson_recorder_known_hosts'
# Over Tailscale the Jetson copies about 0.1 MiB/s, so large uploads wait for the USB cable.
$TailscaleUploadLimit = 50MB
$TestTarget = $env:UT27_TEST_TARGET
if ($TestTarget) {
    $JetsonUser, $TestHost = $TestTarget.Split('@')
    $RemoteRoot = $env:UT27_TEST_ROOT
    $Control = "bash $RemoteRoot/jetson/control.sh"
}

function Confirm-Step($question) {
    if ($env:UT27_YES) {
        Write-Host "$question y（UT27_YES）"
        return 'y'
    }
    return Read-Host $question
}

function Stop-WithError($text) {
    Write-Host ''
    Write-Host "失败：$text" -ForegroundColor Red
    exit 1
}

function Initialize-Ssh {
    if (-not (Get-Command ssh -ErrorAction SilentlyContinue)) {
        Stop-WithError '这台电脑没有 ssh 命令。请在 设置 > 系统 > 可选功能 里添加“OpenSSH 客户端”。'
    }
    if (-not (Test-Path $SshDir)) {
        New-Item -ItemType Directory -Path $SshDir | Out-Null
    }
    if (-not (Test-Path $KeyFile)) {
        Write-Host '首次使用，正在生成这台笔记本专用的 SSH 密钥...'
        $keygenArgs = "-q -t ed25519 -f `"$KeyFile`" -N `"`" -C jetson-recorder@$env:COMPUTERNAME"
        Start-Process -FilePath ssh-keygen -ArgumentList $keygenArgs -NoNewWindow -Wait
        if (-not (Test-Path $KeyFile)) {
            Stop-WithError '生成 SSH 密钥失败。'
        }
    }
    Set-Content -Path $KnownHosts -Value "nvidia-desktop $HostKey" -Encoding Ascii
}

function Get-SshOptions {
    return @('-i', $KeyFile, '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
        '-o', 'HostKeyAlias=nvidia-desktop', '-o', 'StrictHostKeyChecking=yes', '-o', 'LogLevel=ERROR',
        '-o', 'ServerAliveInterval=10', '-o', "UserKnownHostsFile=$($KnownHosts.Replace('\', '/'))")
}

function Test-Port($Address) {
    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $pending = $client.BeginConnect($Address, 22, $null, $null)
        if ($pending.AsyncWaitHandle.WaitOne(1500)) {
            $client.EndConnect($pending)
            return $true
        }
        return $false
    } catch {
        return $false
    } finally {
        $client.Close()
    }
}

function Find-Jetson {
    if ($TestTarget) {
        Write-Host "测试：用 ${TestTarget}:$RemoteRoot 代替 Jetson 上的部署包。" -ForegroundColor Yellow
        return $TestHost
    }
    if (Test-Port $UsbAddress) {
        Write-Host "已通过 USB 连接 Jetson（$UsbAddress）。" -ForegroundColor Green
        return $UsbAddress
    }
    if (Test-Port $TailscaleAddress) {
        Write-Host "USB 没连上，改走 Tailscale（$TailscaleAddress）。传大文件会很慢。" -ForegroundColor Yellow
        return $TailscaleAddress
    }
    Stop-WithError '连不上 Jetson。请确认它已开机，并且 USB 线接在 OTG 那个 Type-C 口（笔记本应该出现 L4T-README 盘）。'
}

function Invoke-Jetson($Address, $Command) {
    # -n: the remote commands read no input; without it ssh can wait on a redirected or missing standard input (as in the
    # takeoff package; found when this script ran without a console on 2026-11-26).
    $options = Get-SshOptions
    & ssh -n @options "$JetsonUser@$Address" $Command
}

function Assert-Authorized($Address) {
    $reply = Invoke-Jetson $Address 'echo ready'
    if ($reply -eq 'ready') {
        return
    }
    $publicKey = (Get-Content "$KeyFile.pub" -Raw).Trim()
    try { Set-Clipboard -Value $publicKey } catch { }
    Write-Host ''
    Write-Host 'Jetson 还没有授权这台笔记本。请把下面这一行加进 Jetson 的 ~/.ssh/authorized_keys（已复制到剪贴板），然后再运行一次：' -ForegroundColor Yellow
    Write-Host ''
    Write-Host $publicKey
    exit 1
}

function Get-RemoteHashes($Address, $Paths) {
    # sha256 of the listed package files on the Jetson, by path; a missing file has no entry.
    $hashes = @{}
    $list = ($Paths | ForEach-Object { "'$_'" }) -join ' '
    foreach ($line in @(Invoke-Jetson $Address "cd $RemoteRoot 2>/dev/null && sha256sum -- $list 2>/dev/null")) {
        $parts = $line -split '\s+', 2
        if ($parts.Count -eq 2) { $hashes[$parts[1].TrimStart('*')] = $parts[0] }
    }
    return $hashes
}

function Sync-Package($Address) {
    # The takeoff package's principle: compare the content of every file on the Jetson with manifest.txt, upload what
    # differs.
    $manifestPath = Join-Path $PackageRoot 'manifest.txt'
    if (-not (Test-Path $manifestPath)) {
        Stop-WithError "找不到 $manifestPath，部署包不完整。"
    }
    $local = @(Get-Content $manifestPath -Encoding UTF8 | Where-Object { $_ } | ForEach-Object {
            $parts = $_ -split ' ', 3
            [pscustomobject]@{ Hash = $parts[0]; Size = [int64]$parts[1]; Path = $parts[2] } })
    Write-Host "正在核对 Jetson 上的 $($local.Count) 个文件（逐个算 sha256，约 10 秒）..."
    Invoke-Jetson $Address "mkdir -p $RemoteRoot" | Out-Null
    $paths = $local | ForEach-Object { $_.Path }
    $remote = Get-RemoteHashes $Address $paths
    $todo = @($local | Where-Object { $remote[$_.Path] -ne $_.Hash })
    $options = Get-SshOptions
    if ($todo.Count -eq 0) {
        & scp -q @options $manifestPath "${JetsonUser}@${Address}:$RemoteRoot/manifest.txt"
        Write-Host "Jetson 上的 UT27 部署包已是最新（$($local.Count) 个文件的 sha256 与笔记本一致）。" -ForegroundColor Green
        return $false
    }
    $bytes = ($todo | Measure-Object -Property Size -Sum).Sum
    Write-Host "需要把 $($todo.Count) 个文件（$([math]::Round($bytes / 1MB, 1)) MiB）传到 Jetson："
    $todo | Select-Object -First 12 | ForEach-Object { Write-Host "  $($_.Path)" }
    if ($todo.Count -gt 12) { Write-Host "  ……另外 $($todo.Count - 12) 个" }
    if ($Address -eq $TailscaleAddress -and $bytes -gt $TailscaleUploadLimit) {
        Stop-WithError '走 Tailscale 传这么多数据要几个小时。请接上 USB 线（OTG 口）后再双击一次。'
    }
    $folders = $todo | ForEach-Object { $d = Split-Path -Parent ($_.Path.Replace('/', '\')); if ($d) { $d.Replace('\', '/') } } |
        Sort-Object -Unique
    if ($folders) {
        Invoke-Jetson $Address ("cd $RemoteRoot && mkdir -p " + (($folders | ForEach-Object { "'$_'" }) -join ' ')) | Out-Null
    }
    $started = Get-Date
    foreach ($group in ($todo | Group-Object { Split-Path -Parent ($_.Path.Replace('/', '\')) })) {
        $remoteDir = if ($group.Name) { "$RemoteRoot/$($group.Name.Replace('\', '/'))/" } else { "$RemoteRoot/" }
        # @(...): with a single file the pipeline returns a string, and splatting a string passes its characters to scp.
        $sources = @($group.Group | ForEach-Object { Join-Path $PackageRoot ($_.Path.Replace('/', '\')) })
        $mib = [math]::Round((($group.Group | Measure-Object -Property Size -Sum).Sum) / 1MB, 1)
        Write-Host "上传 $($group.Group.Count) 个文件到 $remoteDir（$mib MiB）"
        & scp -q @options @sources "${JetsonUser}@${Address}:$remoteDir"
        if ($LASTEXITCODE -ne 0) {
            Stop-WithError '上传失败。重新双击即可从没传完的文件继续。'
        }
    }
    & scp -q @options $manifestPath "${JetsonUser}@${Address}:$RemoteRoot/manifest.txt"
    $seconds = [math]::Max(((Get-Date) - $started).TotalSeconds, 0.1)
    Write-Host "部署包已更新：传了 $($todo.Count) 个文件，用时 $([math]::Round($seconds)) 秒。" -ForegroundColor Green
    return $true
}

function Initialize-Jetson($Address, $Updated) {
    $ready = Invoke-Jetson $Address "test -x $RemoteRoot/.venv/bin/python && test -f $RemoteRoot/state/llm.env && echo ready"
    if ($ready -ne 'ready') {
        Write-Host ''
        Write-Host '首次在这台 Jetson 上使用 UT27，正在安装运行环境。第一次可能要 10 到 40 分钟，请不要关闭窗口...' -ForegroundColor Yellow
        Invoke-Jetson $Address "$Control setup" | ForEach-Object { Write-Host $_ }
        if ($LASTEXITCODE -ne 0) {
            Stop-WithError '安装没有完成，原因见上面的输出。请保留这个窗口的内容。'
        }
        $Updated = $true
    }
    $version = (Get-FileHash (Join-Path $PackageRoot 'manifest.txt') -Algorithm SHA256).Hash
    $passed = Invoke-Jetson $Address "cat $RemoteRoot/state/selftest_ok 2>/dev/null"
    if (-not $Updated -and $passed -eq $version) {
        Write-Host '这一版部署包已在 Jetson 上自检通过，跳过自检。'
        return
    }
    Write-Host ''
    Write-Host '正在 Jetson 上加载检测权重和大模型并跑一遍自检（约 1 到 2 分钟）...'
    Invoke-Jetson $Address "$Control selftest" | ForEach-Object { Write-Host $_ }
    $code = $LASTEXITCODE
    # Keep the self-test record of this package version beside the data, as the takeoff package does.
    $record = Invoke-Jetson $Address "ls -1t $RemoteRoot/logs/selftest_*.json 2>/dev/null | head -1"
    if ($record) {
        if (-not (Test-Path $DataRoot)) { New-Item -ItemType Directory -Path $DataRoot | Out-Null }
        & scp -q @(Get-SshOptions) "${JetsonUser}@${Address}:$record" (Join-Path $DataRoot "jetson_selftest_$($version.Substring(0, 16)).json")
    }
    if ($code -eq 0) {
        Invoke-Jetson $Address "mkdir -p $RemoteRoot/state && echo $version > $RemoteRoot/state/selftest_ok" | Out-Null
        Write-Host '自检通过。' -ForegroundColor Green
        return
    }
    Write-Host ''
    Write-Host '自检没有通过，原因见上面的输出（结果也存在 Jetson 的 logs/selftest_*.json）。' -ForegroundColor Yellow
    $answer = Confirm-Step '仍要开始实验吗？输入 y 继续，其他任意内容取消'
    if ($answer -ne 'y') {
        Write-Host '已取消，没有开始实验。'
        exit 1
    }
}

function Read-Options {
    # Returns the argument string of control.sh start, or $null when cancelled.
    Write-Host ''
    Write-Host '控制方式：'
    Write-Host '  1  只记录：飞手手动飞，程序照常计算并记录指令，不给 PX4 发设定值，不切模式（默认，第一次请用这个）'
    Write-Host '  2  自动：飞手解锁 3 秒后，程序自己切 OFFBOARD、起飞、向前飞并跟踪红色潜艇'
    Write-Host '  3  半自动：飞手解锁并自己切 OFFBOARD，之后同 2'
    $mode = if ($env:UT27_YES) { '1' } else { Read-Host '输入 1、2 或 3，直接回车选 1' }
    $options = ''
    if ($mode -eq '2') { $options = 'send' } elseif ($mode -eq '3') { $options = 'send manual-offboard' }
    $height = if ($env:UT27_YES) { '0.6' } else { Read-Host '机体中心现在比水面高多少米？请用尺子量（0.1 到 2）' }
    $value = 0.0
    if (-not [double]::TryParse($height, [Globalization.NumberStyles]::Float, [Globalization.CultureInfo]::InvariantCulture, [ref]$value) -or $value -lt 0.1 -or $value -gt 2) {
        Stop-WithError '高度要填 0.1 到 2 之间的数字，没有开始实验。'
    }
    $options += ' --launch-height ' + $value.ToString([Globalization.CultureInfo]::InvariantCulture)
    Write-Host ''
    Write-Host '任务：'
    Write-Host '  1  空中跟踪后入水继续跟踪（默认）    2  只在空中跟踪，然后降到水面    3  用一句话下达，由大模型理解'
    $task = if ($env:UT27_YES) { '1' } else { Read-Host '输入 1、2 或 3，直接回车选 1' }
    if ($task -eq '2') { $options += ' --goal TRACK' }
    elseif ($task -eq '3') {
        $sentence = (Read-Host '请输入任务，一句话只说一件事，例如：入水跟踪那艘红色潜艇').Replace("'", ' ').Replace('"', ' ')
        $options += " --instruction '$sentence'"
    } else { $options += ' --goal DIVE' }
    if ($mode -eq '2' -or $mode -eq '3') {
        Write-Host ''
        Write-Host '请逐条确认：' -ForegroundColor Yellow
        Write-Host '  - 机头朝水，前方 25 米内没有人和障碍物，目标已在水里、机头前方 3 到 7 米'
        Write-Host '  - 飞手手持遥控器，油门杆放在中位，知道拨哪个开关能切出 OFFBOARD（切出后程序不会再抢回）'
        Write-Host '  - 程序不会解锁。解锁后 3 秒机体会自己起飞，所有人先离开桨叶'
        Write-Host '  - 空中最多 20 秒：第 14 秒起下降；越过 4 m 限高或 25 m 范围、速度估计异常、满 20 秒会直接停电机落水'
        if ((Read-Host '全部满足请输入 yes，其他任意内容取消') -ne 'yes') { return $null }
    }
    return $options
}

function Start-Experiment($Address) {
    $options = Read-Options
    if ($null -eq $options) { Write-Host '已取消，没有开始实验。'; return }
    $extra = ''
    while ($true) {
        Write-Host ''
        Write-Host '正在启动 PX4 链路、录制、检测和跟踪程序（约 1 分钟）...'
        $output = @(Invoke-Jetson $Address "$Control start $options $extra")
        $code = $LASTEXITCODE
        $output | ForEach-Object { Write-Host $_ }
        if ($code -eq 0) {
            Write-Host ''
            if ($options.StartsWith('send')) { Write-Host '程序已就绪，在等飞手解锁。' -ForegroundColor Green }
            else { Write-Host '已开始只记录，飞手可以手动飞。' -ForegroundColor Green }
            Write-Host '拔掉 USB 或关闭窗口不会中断实验。结束后双击“3_停止实验并取回数据.bat”。'
            return
        }
        $hint = $output | Select-String -Pattern 'allow-missing (\S+)' | Select-Object -Last 1
        if ($code -ne 3 -or -not $hint) { Stop-WithError "实验没有启动（错误码 $code），原因见上面的输出。" }
        $missing = $hint.Matches[0].Groups[1].Value
        if ($options.StartsWith('send') -and $missing -match 'camera') { Stop-WithError '没有相机画面，不能自动跟踪。' }
        if ((Confirm-Step "这些数据读不到：$missing。只录其余数据并继续吗？输入 y 确认") -ne 'y') { return }
        $extra = "--allow-missing $missing"
    }
}

function Copy-Run($Address, $Run) {
    $name = $Run.Substring($Run.LastIndexOf('/') + 1)
    $destination = Join-Path $DataRoot $name
    $session = Invoke-Jetson $Address "cat '$Run/recorder_session.txt' 2>/dev/null"
    Write-Host '正在 Jetson 上整理这次的数据（录得越久越慢）...'
    $listing = @(Invoke-Jetson $Address "$Control files '$Run'")
    if ($LASTEXITCODE -ne 0 -or $listing.Count -eq 0) {
        Stop-WithError '读取 Jetson 上的文件列表失败。'
    }
    Write-Host "正在把 $name 复制到 $destination"
    $options = Get-SshOptions
    $started = Get-Date
    $copied = 0
    $total = 0
    foreach ($line in $listing) {
        $parts = $line -split ' ', 2
        if ($parts.Count -ne 2) { continue }
        $size = [int64]$parts[0]
        $path = $parts[1]
        if ($path.StartsWith("$Run/")) {
            $relative = 'ut27/' + $path.Substring($Run.Length + 1)
        } elseif ($session -and $path.StartsWith("$session/")) {
            $relative = 'sensors/' + $path.Substring($session.Length + 1)
        } else {
            continue
        }
        $total += $size
        $target = Join-Path $destination ($relative.Replace('/', '\'))
        if ((Test-Path $target) -and (Get-Item $target).Length -eq $size) {
            continue
        }
        $folder = Split-Path -Parent $target
        if (-not (Test-Path $folder)) {
            New-Item -ItemType Directory -Path $folder | Out-Null
        }
        $partial = "$target.part"
        Write-Host "复制：$relative（$([math]::Round($size / 1MB, 1)) MiB）"
        & scp -q @options "${JetsonUser}@${Address}:$path" $partial
        if ($LASTEXITCODE -ne 0 -or -not (Test-Path $partial) -or (Get-Item $partial).Length -ne $size) {
            Stop-WithError "复制 $relative 失败。Jetson 上的数据还在，重新双击即可继续复制。"
        }
        Move-Item -Force -Path $partial -Destination $target
        $copied += $size
    }
    $seconds = [math]::Max(((Get-Date) - $started).TotalSeconds, 0.1)
    Write-Host "复制完成，共 $([math]::Round($total / 1MB, 1)) MiB。" -ForegroundColor Green
    if ($copied -gt 0) {
        Write-Host "本次复制速度约 $([math]::Round($copied / 1MB / $seconds, 1)) MiB/s。"
    }
    $sensors = Join-Path $destination 'sensors'
    $archive = Join-Path $sensors 'unpacked.tar'
    if (Test-Path $archive) {
        Write-Host '正在解压图片和 CSV...'
        Push-Location $sensors
        & tar -xf unpacked.tar
        $tarCode = $LASTEXITCODE
        Pop-Location
        if ($tarCode -ne 0) {
            Stop-WithError '解压失败。压缩包还在 sensors 文件夹里，重新双击即可再试。'
        }
        Remove-Item $archive
        Invoke-Jetson $Address "rm -f '$session/unpacked.tar'" | Out-Null
    }
    Write-Host "UT27 的记录（每 0.1 s 的状态和指令 ut27.jsonl、阶段 ut27_summary.json、深度、检测）：$(Join-Path $destination 'ut27')"
    if (Test-Path $sensors) {
        Write-Host "传感器录制（bag、PX4 原始日志、左右目图片、CSV）：$sensors"
    }
    Write-Host 'Jetson 上的原始数据没有删除。'
    if ($env:OS -eq 'Windows_NT' -and -not $TestTarget) {
        Start-Process explorer.exe $destination
    }
}

function Stop-Experiment($Address) {
    Write-Host '正在停止 UT27 并保存录制...'
    $output = @(Invoke-Jetson $Address "$Control stop")
    $output | ForEach-Object { if ($_ -notmatch '^RUN ') { Write-Host $_ } }
    $run = $output | Where-Object { $_ -match '^RUN ' } | Select-Object -Last 1
    if ($run) {
        $run = $run.Substring(4).Trim()
    } else {
        $run = Invoke-Jetson $Address "$Control latest"
        if (-not $run) {
            Stop-WithError 'Jetson 上没有找到 UT27 的实验记录。'
        }
        Write-Host "没有正在进行的实验，取回最近一次：$run" -ForegroundColor Yellow
    }
    Copy-Run $Address $run
}

Initialize-Ssh
$address = Find-Jetson
Assert-Authorized $address
if ($Action -eq 'start') {
    $running = Invoke-Jetson $address "test -f $RemoteRoot/state/run && cat $RemoteRoot/state/run"
    if ($running) {
        Stop-WithError "上一次实验还在运行（$running）。请先双击桌面文件夹“UT27实验_启动与回收”里的“3_停止实验并取回数据.bat”。"
    }
    $updated = Sync-Package $address
    Initialize-Jetson $address $updated
    Start-Experiment $address
} elseif ($Action -eq 'sync') {
    $running = Invoke-Jetson $address "test -f $RemoteRoot/state/run && cat $RemoteRoot/state/run"
    if ($running) {
        Stop-WithError "实验正在运行（$running）。请先停止实验，再更新部署包。"
    }
    $updated = Sync-Package $address
    Initialize-Jetson $address $updated
    Write-Host '部署包和自检都已就绪，没有开始实验。' -ForegroundColor Green
} elseif ($Action -eq 'say') {
    $sentence = (Read-Host '请输入新的指令，例如：先别追了，停在那儿').Replace("'", ' ').Replace('"', ' ')
    Invoke-Jetson $address "$Control say '$sentence'" | ForEach-Object { Write-Host $_ }
} else {
    Stop-Experiment $address
}
