param([switch]$SelfTest)
# ============================================================================
#  麦克纳姆轮小车 · 图形上位机（与 2026-12-20 修复后的固件配套）
#  ---------------------------------------------------------------------------
#  串口：115200 8N1，HC-05 蓝牙 SPP
#  底盘命令（单 ASCII 字节）：F前进 B后退 L左移 R右移 Q左转 E右转 0停车
#  车速：+ / -，每次 5，范围 25..70；上电默认 25
#  舵机点动（单 ASCII 字节）：q/w=A-/+  e/r=B-/+  t/y=C-/+  u/i=D-/+  m复位
#  绝对脉宽（7 字节）：11 06 A1..A4 低字节 高字节 12 23
#  回传：U=车速设置  S=实际舵机脉宽  T/A/O/D=底盘  V/C/X/Y/W/H=视觉
#  注意：本版固件没有模式切换、自动搬运/码垛、臂速寄存器，本界面不再发送
#        那些旧协议帧，也不再显示“已握手”之类的假确认。
# ============================================================================

$ErrorActionPreference = 'Stop'
$script:Root = $PSScriptRoot
if (-not $script:Root) { $script:Root = Split-Path -Parent $MyInvocation.MyCommand.Path }
$script:LogFile = Join-Path $script:Root '上位机_错误.log'
$script:LogPath = Join-Path $script:Root '上位机_运行日志.txt'

try {
    if ((Test-Path -LiteralPath $script:LogPath) -and ((Get-Item -LiteralPath $script:LogPath).Length -gt 1MB)) {
        Move-Item -LiteralPath $script:LogPath -Destination ($script:LogPath + '.old') -Force
    }
    [System.IO.File]::AppendAllText($script:LogPath, ("`r`n===== 启动 " + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss') + " · 固件协议 v2 =====`r`n"))
} catch { $script:LogPath = $null }

trap {
    $m = $_.Exception.ToString()
    try { [System.IO.File]::AppendAllText($script:LogFile, ("[{0}] {1}`r`n" -f (Get-Date), $m)) } catch { }
    try { if ($script:Ready) { [void][System.Windows.Forms.MessageBox]::Show($m, '上位机运行异常') } } catch { }
    try { Write-Host $m -ForegroundColor Red } catch { }
    exit 1
}

# ---------------------------------------------------------------- 全局状态
$script:CarMac = '98DA50033607'
$script:BaudRate = 115200
$script:Sp = $null
$script:OpenedPort = ''
$script:Ready = $false
$script:TxFrames = 0
$script:RxBytes = 0
$script:ValidLines = 0
$script:RxText = ''
$script:LastValidRx = $null
$script:WasHealthy = $false
$script:Ports = @()
$script:PortMap = @{}
$script:Telemetry = @{ T = $null; A = $null; O = $null; D = $null; U = $null; S = $null; V = $null; C = $null; X = $null; Y = $null; W = $null; H = $null; NavState = $null; NavW = $null; NavTw = $null; NavX = $null; NavTx = $null; NavRetry = $null; NavCal = $null; NavErr = $null }
$script:NavNames = @{ 0='待机/手动'; 1='原地对中'; 2='视觉靠近中'; 3='停车复核'; 4='已到位（可抓取）'; 5='太近，请人工后退'; 6='目标丢失，已停车'; 7='超时，已停车'; 8='多次仍偏小，已停车'; 9='过近，后退修正中'; 10='伸臂到抓取位'; 11='夹紧红块'; 12='抬起红块'; 13='抓取完成（保持）'; 14='转移中：A/B/C同时转动，夹爪仍夹紧'; 15='A/B/C等待结束，最后松爪中'; 16='放置完成（已按2480/1330/2500松爪）'; 17='360°扫描找红块中'; 18='已看到红块，停车确认中'; 19='360°扫描未找到红块，已停车' }
$script:NavErrNames = @{ 0=''; 1='车辆未完全停稳'; 2='红块样本不足'; 3='目标值异常'; 4='尚未记录抓取位目标'; 5='尚未视觉到位，先完成②并等状态4' }
$script:ServoPulse = $null
$script:HeldArmId = $null
$script:ActiveIds = @{}
$script:KeysDown = @{}
$script:PoseList = @()
$script:PosePath = Join-Path $script:Root 'arm_poses.json'

Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
[System.Windows.Forms.Application]::EnableVisualStyles()
[System.Windows.Forms.Application]::SetCompatibleTextRenderingDefault($false)

# 按钮不抢键盘焦点：否则点过按钮后按空格，可能变成“再点一次那个按钮”。
$script:BtnType = [System.Windows.Forms.Button]
try {
    $btnCode = @'
using System;
using System.Windows.Forms;
namespace CarGuiV2 {
    public class NoFocusButton : Button {
        public NoFocusButton() { SetStyle(ControlStyles.Selectable, false); }
        protected override bool ShowFocusCues { get { return false; } }
    }
}
'@
    Add-Type -TypeDefinition $btnCode -ReferencedAssemblies @([System.Windows.Forms.Form].Assembly.Location, [System.Drawing.Color].Assembly.Location) -ErrorAction Stop -WarningAction SilentlyContinue
    $script:BtnType = [CarGuiV2.NoFocusButton]
} catch { $script:BtnType = [System.Windows.Forms.Button] }

# ---------------------------------------------------------------- 命令表
# Code 是一个 ASCII 字节；FrameText 仅用于日志/提示。绝对脉宽帧只由姿势窗口发送。
$script:Actions = @{
    fwd       = [pscustomobject]@{ Id='fwd';       Name='前进';       Key='W'; Kind='move'; Code=[byte]0x46; Axis=0; Sign= 0 }
    back      = [pscustomobject]@{ Id='back';      Name='后退';       Key='S'; Kind='move'; Code=[byte]0x42; Axis=0; Sign= 0 }
    left      = [pscustomobject]@{ Id='left';      Name='左平移';     Key='A'; Kind='move'; Code=[byte]0x4C; Axis=0; Sign= 0 }
    right     = [pscustomobject]@{ Id='right';     Name='右平移';     Key='D'; Kind='move'; Code=[byte]0x52; Axis=0; Sign= 0 }
    lcircle   = [pscustomobject]@{ Id='lcircle';   Name='左转圈';     Key='Q'; Kind='move'; Code=[byte]0x51; Axis=0; Sign= 0 }
    rcircle   = [pscustomobject]@{ Id='rcircle';   Name='右转圈';     Key='E'; Kind='move'; Code=[byte]0x45; Axis=0; Sign= 0 }
    stop      = [pscustomobject]@{ Id='stop';      Name='停车';       Key='Spacebar'; Kind='stop'; Code=[byte]0x30; Axis=0; Sign= 0 }
    spd_up    = [pscustomobject]@{ Id='spd_up';    Name='车速 +5';    Key='OemPlus';  Kind='speed'; Code=[byte]0x2B; Axis=0; Sign= 1 }
    spd_dn    = [pscustomobject]@{ Id='spd_dn';    Name='车速 -5';    Key='OemMinus'; Kind='speed'; Code=[byte]0x2D; Axis=0; Sign=-1 }
    a_minus   = [pscustomobject]@{ Id='a_minus';   Name='A 轴 −';     Key='D1'; Kind='arm'; Code=[byte]0x71; Axis=1; Sign=-1 }
    a_plus    = [pscustomobject]@{ Id='a_plus';    Name='A 轴 +';     Key='D2'; Kind='arm'; Code=[byte]0x77; Axis=1; Sign= 1 }
    b_minus   = [pscustomobject]@{ Id='b_minus';   Name='B 轴 −';     Key='D3'; Kind='arm'; Code=[byte]0x65; Axis=2; Sign=-1 }
    b_plus    = [pscustomobject]@{ Id='b_plus';    Name='B 轴 +';     Key='D4'; Kind='arm'; Code=[byte]0x72; Axis=2; Sign= 1 }
    c_plus    = [pscustomobject]@{ Id='c_plus';    Name='C 轴 +';     Key='D5'; Kind='arm'; Code=[byte]0x79; Axis=3; Sign= 1 }
    c_minus   = [pscustomobject]@{ Id='c_minus';   Name='C 轴 −';     Key='D6'; Kind='arm'; Code=[byte]0x74; Axis=3; Sign=-1 }
    d_minus   = [pscustomobject]@{ Id='d_minus';   Name='D 轴 −';     Key='D7'; Kind='arm'; Code=[byte]0x75; Axis=4; Sign=-1 }
    d_plus    = [pscustomobject]@{ Id='d_plus';    Name='D 轴 +';     Key='D8'; Kind='arm'; Code=[byte]0x69; Axis=4; Sign= 1 }
    arm_reset = [pscustomobject]@{ Id='arm_reset'; Name='机械臂复位'; Key='R';  Kind='reset'; Code=[byte]0x6D; Axis=0; Sign=0 }
    vis_cal   = [pscustomobject]@{ Id='vis_cal';   Name='记录视觉抓取位'; Key=''; Kind='navcal'; Code=[byte]0x76; Axis=0; Sign=0 }
    vis_start = [pscustomobject]@{ Id='vis_start'; Name='开始视觉靠近';   Key=''; Kind='navstart'; Code=[byte]0x56; Axis=0; Sign=0 }
    grasp_auto = [pscustomobject]@{ Id='grasp_auto'; Name='自动抓取红块'; Key=''; Kind='navgrasp'; Code=[byte]0x47; Axis=0; Sign=0 }
    auto_pick = [pscustomobject]@{ Id='auto_pick'; Name='一键靠近并抓取'; Key=''; Kind='navpick'; Code=[byte]0x48; Axis=0; Sign=0 }
    scan_pick = [pscustomobject]@{ Id='scan_pick'; Name='360°扫描找红块并抓取'; Key=''; Kind='navscan'; Code=[byte]0x54; Axis=0; Sign=0 }
}
$script:MoveIds = @('fwd', 'back', 'left', 'right', 'lcircle', 'rcircle')

function Get-Vk([string]$name) {
    if (-not $name) { return $null }
    switch ($name) {
        'Spacebar'         { return 32 }
        'OemPlus'          { return 187 }
        'OemMinus'         { return 189 }
        'Add'              { return 107 }
        'Subtract'         { return 109 }
    }
    if ($name -match '^D(\d)$') { return (48 + [int]$Matches[1]) }
    if ($name -match '^NumPad(\d)$') { return (96 + [int]$Matches[1]) }
    if ($name.Length -eq 1) { return [int][char]$name.ToUpper() }
    return $null
}

function Key-Label([string]$name) {
    switch ($name) {
        'OemPlus'  { return '+' }
        'OemMinus' { return '-' }
        default    { return $name }
    }
}

$script:KeyMap = @{}
foreach ($a in $script:Actions.Values) {
    if ($a.Key) {
        $vk = Get-Vk $a.Key
        if ($null -ne $vk) { $script:KeyMap[[int]$vk] = $a.Id }
    }
}
foreach ($kv in @{ NumPad1='a_minus'; NumPad2='a_plus'; NumPad3='b_minus'; NumPad4='b_plus'; NumPad5='c_plus'; NumPad6='c_minus'; NumPad7='d_minus'; NumPad8='d_plus'; Add='spd_up'; Subtract='spd_dn' }.GetEnumerator()) {
    $vk = Get-Vk $kv.Key
    if ($null -ne $vk) { $script:KeyMap[[int]$vk] = $kv.Value }
}

$script:AxisLimits = @{ 1=@{Min=500; Max=2500}; 2=@{Min=500; Max=2500}; 3=@{Min=500; Max=2500}; 4=@{Min=900; Max=1900} }
$script:AxisNames = @{ 1='A'; 2='B'; 3='C'; 4='D' }

# ---------------------------------------------------------------- 基础工具
function C([string]$hex) { return [System.Drawing.ColorTranslator]::FromHtml($hex) }
function P([int]$x, [int]$y) { return (New-Object System.Drawing.Point($x, $y)) }
function S([int]$w, [int]$h) { return (New-Object System.Drawing.Size($w, $h)) }

function Write-Log([string]$msg, [string]$color = '#D4D4D4') {
    try {
        if ($script:LogPath) { [System.IO.File]::AppendAllText($script:LogPath, ((Get-Date -Format 'HH:mm:ss.fff') + '  ' + $msg + "`r`n")) }
    } catch { }
    if (-not $script:Ready) { Write-Host $msg; return }
    try {
        $t = Get-Date -Format 'HH:mm:ss'
        if ($script:Rtb.TextLength -gt 60000) { $script:Rtb.Clear() }
        $script:Rtb.SelectionStart = $script:Rtb.TextLength
        $script:Rtb.SelectionLength = 0
        $script:Rtb.SelectionColor = C $color
        $script:Rtb.AppendText("[$t] $msg`r`n")
        $script:Rtb.ScrollToCaret()
    } catch { }
}

$FntBase  = New-Object System.Drawing.Font('Microsoft YaHei UI', 9)
$FntBold  = New-Object System.Drawing.Font('Microsoft YaHei UI', 9.5, [System.Drawing.FontStyle]::Bold)
$FntBig   = New-Object System.Drawing.Font('Microsoft YaHei UI', 13, [System.Drawing.FontStyle]::Bold)
$FntMid   = New-Object System.Drawing.Font('Microsoft YaHei UI', 10.5, [System.Drawing.FontStyle]::Bold)
$FntSmall = New-Object System.Drawing.Font('Microsoft YaHei UI', 8.5)
$FntMono  = New-Object System.Drawing.Font('Consolas', 9)

function New-PulseFrame([int]$axis, [int]$us) {
    if ($axis -lt 1 -or $axis -gt 4) { throw '舵机轴号必须是 1..4' }
    $lim = $script:AxisLimits[$axis]
    if ($us -lt $lim.Min -or $us -gt $lim.Max) { throw ('脉宽越界：轴 ' + $axis + ' 允许 ' + $lim.Min + '..' + $lim.Max) }
    return [byte[]]@(0x11, 0x06, [byte](0xA0 -bor $axis), [byte]($us -band 0xFF), [byte](($us -shr 8) -band 0xFF), 0x12, 0x23)
}

function Format-Hex([byte[]]$bytes) {
    return (($bytes | ForEach-Object { $_.ToString('X2') }) -join ' ')
}

# ---------------------------------------------------------------- 串口枚举
function Get-BtPortMap {
    $out = New-Object System.Collections.ArrayList
    $base = 'HKLM:\SYSTEM\CurrentControlSet\Enum\BTHENUM'
    $guid = '{00001101-0000-1000-8000-00805F9B34FB}'
    try {
        foreach ($svc in @(Get-ChildItem -Path $base -ErrorAction SilentlyContinue | Where-Object { $_.PSChildName -like ($guid + '*') })) {
            foreach ($dev in @(Get-ChildItem -Path $svc.PSPath -ErrorAction SilentlyContinue)) {
                $pn = $null
                try {
                    $dp = Join-Path $dev.PSPath 'Device Parameters'
                    if (Test-Path -LiteralPath $dp) { $pn = (Get-ItemProperty -LiteralPath $dp -ErrorAction SilentlyContinue).PortName }
                } catch { }
                if (-not $pn) { continue }
                $mac = ''
                $m = [regex]::Match($dev.PSChildName, '&([0-9A-Fa-f]{12})_')
                if ($m.Success) { $mac = $m.Groups[1].Value.ToUpper() }
                [void]$out.Add([pscustomobject]@{ Port = [string]$pn; Mac = $mac })
            }
        }
    } catch { }
    return @($out)
}

function Get-PortList {
    $list = New-Object System.Collections.ArrayList
    $seen = @{}
    foreach ($b in @(Get-BtPortMap)) {
        if ($seen.ContainsKey($b.Port)) { continue }
        $seen[$b.Port] = $true
        $src = '蓝牙SPP'
        if ($b.Mac -and $b.Mac -ne '000000000000') { $src = '蓝牙 ' + $b.Mac }
        [void]$list.Add([pscustomobject]@{ Port = $b.Port; Source = $src; IsCar = ($b.Mac -eq $script:CarMac); Mac = $b.Mac })
    }
    try {
        foreach ($p in @([System.IO.Ports.SerialPort]::GetPortNames())) {
            if ($seen.ContainsKey($p)) { continue }
            $seen[$p] = $true
            [void]$list.Add([pscustomobject]@{ Port = $p; Source = '本地串口/USB'; IsCar = $false; Mac = '' })
        }
    } catch { }
    return @($list | Sort-Object @{ Expression = { if ($_.IsCar) { 0 } else { 1 } } }, Port)
}

function Get-PortLabel($p) {
    if ($p.IsCar) { return ($p.Port + '   * 小车蓝牙') }
    if ($p.Source -ne '本地串口/USB') { return ($p.Port + '   (' + $p.Source + ')') }
    return [string]$p.Port
}

function Refresh-Ports {
    if (-not $script:Ready) { return }
    try { $script:CbPort.Items.Clear() } catch { }
    $script:PortMap = @{}
    $script:Ports = @(Get-PortList)
    foreach ($p in $script:Ports) {
        $lab = Get-PortLabel $p
        [void]$script:CbPort.Items.Add($lab)
        $script:PortMap[$lab] = $p.Port
    }
    if ($script:PortMap.ContainsValue($script:OpenedPort)) {
        foreach ($k in $script:PortMap.Keys) { if ($script:PortMap[$k] -eq $script:OpenedPort) { $script:CbPort.Text = $k; break } }
    } elseif ($script:CbPort.Items.Count -gt 0) { $script:CbPort.SelectedIndex = 0 }
    Write-Log ('扫描到 ' + $script:Ports.Count + ' 个串口：') '#8A93A0'
    foreach ($p in $script:Ports) {
        $mark = ''; if ($p.IsCar) { $mark = '   <<= 小车' }
        Write-Log ('   ' + $p.Port.PadRight(6) + ' ' + $p.Source + $mark) '#8A93A0'
    }
    if (@($script:Ports | Where-Object { $_.IsCar }).Count -eq 0) {
        Write-Log '! 没有按蓝牙地址认出小车口；请确认 HC-05 已配对，必要时手动选 COM 口。' '#FFB86C'
    }
}

function Get-SelectedPort {
    $t = [string]$script:CbPort.Text
    if (-not $t) { return $null }
    if ($script:PortMap.ContainsKey($t)) { return [string]$script:PortMap[$t] }
    $m = [regex]::Match($t, '(?i)COM\d+')
    if ($m.Success) { return $m.Value.ToUpper() }
    return $null
}

# ---------------------------------------------------------------- 状态 / 回传
function Test-LinkHealthy {
    if (-not ($script:Sp -and $script:Sp.IsOpen)) { return $false }
    if ($null -eq $script:LastValidRx) { return $false }
    return (((Get-Date) - $script:LastValidRx).TotalMilliseconds -lt 1200)
}

function Update-Counts {
    if (-not $script:Ready) { return }
    try { $script:LblCount.Text = ('已发 {0} 个命令/帧   ·   已收 {1} 字节   ·   有效回传 {2} 行' -f $script:TxFrames, $script:RxBytes, $script:ValidLines) } catch { }
}

function Update-LinkUi {
    if (-not $script:Ready) { return }
    if ($script:Sp -and $script:Sp.IsOpen) {
        $script:BtnConn.Text = '断开'
        if (Test-LinkHealthy) {
            $script:LedPanel.BackColor = C '#27AE60'
            $script:LblConn.Text = ('已连接 ' + $script:OpenedPort + ' · STM32 回传正常')
            $script:LblConn.ForeColor = C '#1D6B3A'
        } else {
            $script:LedPanel.BackColor = C '#E8A33D'
            $script:LblConn.Text = ('已打开 ' + $script:OpenedPort + ' · 没收到有效回传')
            $script:LblConn.ForeColor = C '#B7791F'
        }
    } else {
        $script:BtnConn.Text = '连接'
        $script:LedPanel.BackColor = C '#9AA5B1'
        $script:LblConn.Text = '未连接'
        $script:LblConn.ForeColor = C '#6B7684'
    }
}

function Update-LiveView {
    if (-not $script:Ready) { return }
    if (-not (Test-LinkHealthy)) {
        try { if ($script:LblNav) { $script:LblNav.Text = '视觉靠近：等待 STM32 回传状态'; $script:LblNav.ForeColor = C '#6B7684' } } catch { }
        try { if ($script:BtnGrasp) { $script:BtnGrasp.Enabled = $false }; if ($script:BtnPick) { $script:BtnPick.Enabled = $false }; if ($script:BtnScan) { $script:BtnScan.Enabled = $false } } catch { }
        if ($script:Sp -and $script:Sp.IsOpen) {
            $script:LblLive.Text = "串口已打开，但还没收到固件回传。`r`n先确认小车已烧最新固件并上电；没有有效回传时，本界面不会发动作命令。"
        } else {
            $script:LblLive.Text = "未连接。`r`n连接后，这里只显示 STM32 真正回传的状态。"
        }
        return
    }
    $t = $script:Telemetry
    $spd = '—'; if ($null -ne $t.U) { $spd = [string]$t.U }
    $servo = '—'
    if ($script:ServoPulse -and $script:ServoPulse.Count -eq 4) {
        $servo = ('A={0}   B={1}   C={2}   D={3}' -f $script:ServoPulse[0], $script:ServoPulse[1], $script:ServoPulse[2], $script:ServoPulse[3])
    }
    $chassis = ('T={0}  A={1}  O={2}  D={3}' -f $t.T, $t.A, $t.O, $t.D)
    $vision = ('有效={0}  颜色={1}  cx={2} cy={3}  w={4} h={5}' -f $t.V, $t.C, $t.X, $t.Y, $t.W, $t.H)
    $script:LblLive.Text = @(
        ('车速设置 U = ' + $spd)
        ('舵机回传 S = ' + $servo)
        ('底盘回传 ' + $chassis)
        ('视觉回传 ' + $vision)
    ) -join "`r`n"
    if ($script:LblNav) {
        if ($null -eq $t.NavState) {
            $script:LblNav.Text = '视觉靠近：固件未回传 N= 状态（可能还没烧带 L09 的新固件）'
            $script:LblNav.ForeColor = C '#B7791F'
            try { if ($script:BtnGrasp) { $script:BtnGrasp.Enabled = $false }; if ($script:BtnPick) { $script:BtnPick.Enabled = $false }; if ($script:BtnScan) { $script:BtnScan.Enabled = $false } } catch { }
        } else {
            $ns = [int]$t.NavState
            $nm = $script:NavNames[$ns]; if (-not $nm) { $nm = '未知状态' }
            $nv = ('视觉靠近：{0}  ·  W={1}→目标{2}  ·  cx={3}→目标{4}  ·  复测{5}' -f $nm, $t.NavW, $t.NavTw, $t.NavX, $t.NavTx, $t.NavRetry)
            if ($ns -eq 0 -and [int]$t.NavCal -eq 1) { $nv += '  ·  目标已记录' }
            if ([int]$t.NavErr -ne 0) { $ne = $script:NavErrNames[[int]$t.NavErr]; if (-not $ne) { $ne = '操作未接受' }; $nv += '  ! ' + $ne }
            $script:LblNav.Text = $nv
            if ([int]$t.NavErr -ne 0 -or $ns -in @(5,6,7,8,19)) { $script:LblNav.ForeColor = C '#B7791F' }
            elseif ($ns -in @(4,13,16)) { $script:LblNav.ForeColor = C '#1D6B3A' }
            elseif ($ns -in @(1,2,3,9,10,11,12,14,15,17,18)) { $script:LblNav.ForeColor = C '#2C6FBB' }
            else { $script:LblNav.ForeColor = C '#4B6478' }
            try { if ($script:BtnGrasp) { $script:BtnGrasp.Enabled = ($ns -eq 4 -and [int]$t.NavErr -eq 0) } } catch { }
            try { if ($script:BtnPick) { $script:BtnPick.Enabled = (-not (Test-NavActive) -and [int]$t.NavCal -eq 1) } } catch { }
            try { if ($script:BtnScan) { $script:BtnScan.Enabled = (-not (Test-NavActive) -and [int]$t.NavCal -eq 1) } } catch { }
        }
    }
}

function Update-TelemetryFromLine([string]$line) {
    $known = $true
    if ($line -match '^T=(-?\d+) A=(-?\d+) O=(-?\d+) D=(-?\d+)') {
        $script:Telemetry.T = [int]$Matches[1]; $script:Telemetry.A = [int]$Matches[2]
        $script:Telemetry.O = [int]$Matches[3]; $script:Telemetry.D = [int]$Matches[4]
    } elseif ($line -match '^U=(\d+)') {
        $script:Telemetry.U = [int]$Matches[1]
    } elseif ($line -match '^S=(\d+),(\d+),(\d+),(\d+)') {
        $script:ServoPulse = @([int]$Matches[1], [int]$Matches[2], [int]$Matches[3], [int]$Matches[4])
        $script:Telemetry.S = $script:ServoPulse
    } elseif ($line -match '^V=(\d+) C=(\d+) X=(-?\d+) Y=(-?\d+) W=(\d+) H=(\d+)') {
        $script:Telemetry.V = [int]$Matches[1]; $script:Telemetry.C = [int]$Matches[2]
        $script:Telemetry.X = [int]$Matches[3]; $script:Telemetry.Y = [int]$Matches[4]
        $script:Telemetry.W = [int]$Matches[5]; $script:Telemetry.H = [int]$Matches[6]
    } elseif ($line -match '^N=(\d+),W=(\d+),TW=(\d+),X=(\d+),TX=(\d+),R=(\d+),C=(\d+),E=(\d+)') {
        $script:Telemetry.NavState = [int]$Matches[1]; $script:Telemetry.NavW = [int]$Matches[2]
        $script:Telemetry.NavTw = [int]$Matches[3]; $script:Telemetry.NavX = [int]$Matches[4]
        $script:Telemetry.NavTx = [int]$Matches[5]; $script:Telemetry.NavRetry = [int]$Matches[6]
        $script:Telemetry.NavCal = [int]$Matches[7]; $script:Telemetry.NavErr = [int]$Matches[8]
    } else {
        $known = $false
    }
    if ($known) {
        $script:LastValidRx = Get-Date
        $script:ValidLines++
        Update-LiveView
        Update-Counts
    }
}

function Pump-Serial {
    if (-not ($script:Sp -and $script:Sp.IsOpen)) { return }
    try {
        $guard = 0
        while ($script:Sp.BytesToRead -gt 0 -and $guard -lt 64) {
            $guard++
            $chunk = $script:Sp.ReadExisting()
            if (-not $chunk) { break }
            $script:RxBytes += $chunk.Length
            $script:RxText += $chunk
            while (($idx = $script:RxText.IndexOf("`n")) -ge 0) {
                $line = $script:RxText.Substring(0, $idx)
                $script:RxText = $script:RxText.Substring($idx + 1)
                if ($line.EndsWith("`r")) { $line = $line.Substring(0, $line.Length - 1) }
                if ($line) { Update-TelemetryFromLine $line }
            }
            if ($script:RxText.Length -gt 4096) { $script:RxText = $script:RxText.Substring($script:RxText.Length - 512) }
        }
    } catch {
        Write-Log ('x 串口读取异常：' + $_.Exception.GetBaseException().Message) '#FF7B72'
        Disconnect-Port
    }
}

function Tick-Serial {
    Pump-Serial
    if (-not ($script:Sp -and $script:Sp.IsOpen)) { return }
    $healthy = Test-LinkHealthy
    if ($healthy -and -not $script:WasHealthy) {
        Write-Log ('OK 收到 STM32 的有效回传：' + $script:OpenedPort + ' 通信正常') '#6FD08C'
    } elseif (-not $healthy -and $script:WasHealthy) {
        Write-Log '! 有效回传中断超过 1.2 秒：动作命令已暂停，直到回传恢复。若正在动，请按空格或断电。' '#FFB86C'
        $script:HeldArmId = $null
        try { $script:ArmTimer.Stop() } catch { }
    }
    $script:WasHealthy = $healthy
    Update-LinkUi
    Update-LiveView
    Update-Counts
}

function Test-CanSend {
    if (-not ($script:Sp -and $script:Sp.IsOpen)) {
        Write-Log 'x 未连接串口，动作未发送。先点【连接】。' '#FFB86C'
        return $false
    }
    if (-not (Test-LinkHealthy)) {
        Write-Log 'x 没收到有效的 STM32 回传，拒绝动作；先确认已烧最新固件、回传恢复。' '#FFB86C'
        return $false
    }
    return $true
}

# ---------------------------------------------------------------- 发送
function Send-RawByte([byte]$code, [string]$label, [switch]$Quiet) {
    if (-not ($script:Sp -and $script:Sp.IsOpen)) { return $false }
    try {
        $one = [byte[]]@($code)
        $script:Sp.Write($one, 0, 1)
        $script:TxFrames++
        if (-not $Quiet) {
            $shown = [string][char]$code
            if ($code -eq 0x0D) { $shown = '\\r' }
            Write-Log ('→ ' + $label + '   [单字节 ' + $code.ToString('X2') + ' = ' + [char]$code + ']') '#9ECBFF'
        }
        Update-Counts
        return $true
    } catch {
        Write-Log ('x 发送失败：' + $_.Exception.GetBaseException().Message) '#FF7B72'
        Disconnect-Port
        return $false
    }
}

function Test-ArmStepAllowed($a) {
    if (-not $script:ServoPulse -or $script:ServoPulse.Count -ne 4) {
        Write-Log '! 还没收到 S=舵机回传，不知道当前脉宽；先等状态区显示 S= 再点动。' '#FFB86C'
        return $false
    }
    $lim = $script:AxisLimits[$a.Axis]
    $cur = [int]$script:ServoPulse[$a.Axis - 1]
    if ($a.Sign -gt 0 -and $cur -ge $lim.Max) {
        Write-Log ('! ' + $script:AxisNames[$a.Axis] + ' 轴已在软件上限 ' + $lim.Max + 'us，停止发送。') '#FFB86C'
        return $false
    }
    if ($a.Sign -lt 0 -and $cur -le $lim.Min) {
        Write-Log ('! ' + $script:AxisNames[$a.Axis] + ' 轴已在软件下限 ' + $lim.Min + 'us，停止发送。') '#FFB86C'
        return $false
    }
    return $true
}

function Stop-ArmRepeat {
    try { $script:ArmTimer.Stop() } catch { }
    $script:HeldArmId = $null
}

function Invoke-EmergencyStop([string]$why) {
    Stop-ArmRepeat
    $script:ActiveIds = @{}
    if ($script:Sp -and $script:Sp.IsOpen) {
        $ok = Send-RawByte 0x30 '停车（无论是否收到回传都尝试发）' -Quiet
        if ($ok) { Write-Log ('发送停车 0   [' + $why + ']') '#6FD08C' }
        else { Write-Log 'x 停车字节发送失败！请立即切断小车电机电源。' '#FF7B72' }
    } else { Write-Log ('! 要求停车，但串口未连接；如小车在动请立即断电。[' + $why + ']') '#FFB86C' }
}

function Test-NavActive {
    $n = $script:Telemetry.NavState
    return ($null -ne $n -and [int]$n -in @(1,2,3,9,10,11,12,13,14,15,16,17,18))
}

function Start-Action([string]$id) {
    $a = $script:Actions[$id]
    if (-not $a) { return $false }
    if (Test-NavActive) { Write-Log '! 视觉靠近正在执行，手动键已忽略；按空格或【停车】会立即退出并停车。' '#FFB86C'; return $false }
    if (-not (Test-CanSend)) { return $false }
    if ($a.Kind -eq 'move') {
        if ($script:ActiveIds.ContainsKey($id)) { return $true }
        if (Send-RawByte $a.Code $a.Name) { $script:ActiveIds[$id] = $true; return $true }
        return $false
    }
    if ($a.Kind -eq 'arm') {
        if ($script:HeldArmId) { return $false }
        if (-not (Test-ArmStepAllowed $a)) { return $false }
        if (-not (Send-RawByte $a.Code ($a.Name + '（点动一步）'))) { return $false }
        $script:HeldArmId = $id
        $script:ArmTimer.Start()
        return $true
    }
    return $false
}

function Stop-Action([string]$id) {
    $a = $script:Actions[$id]
    if (-not $a) { return }
    if ($a.Kind -eq 'arm') {
        if ($script:HeldArmId -eq $id) { Stop-ArmRepeat }
        return
    }
    if ($a.Kind -eq 'move') {
        if (-not $script:ActiveIds.ContainsKey($id)) { return }
        $script:ActiveIds.Remove($id)
        if ($script:CbHold.Checked -and $script:Sp -and $script:Sp.IsOpen) {
            if (Send-RawByte 0x30 ('松手停车 ← ' + $a.Name) -Quiet) { Write-Log ('← 松手停车（' + $a.Name + '）  [单字节 30]') '#8A93A0' }
        }
    }
}

function Release-Everything([string]$why) {
    $hadMove = $false
    foreach ($id in @($script:ActiveIds.Keys)) { if ($script:Actions[$id].Kind -eq 'move') { $hadMove = $true } }
    $navActive = Test-NavActive
    Stop-ArmRepeat
    $script:ActiveIds = @{}
    $script:KeysDown = @{}
    if (($hadMove -or $navActive) -and $script:Sp -and $script:Sp.IsOpen) {
        if (Send-RawByte 0x30 ('停车 ← ' + $why) -Quiet) { Write-Log ('安全停车 0  [' + $why + ']') '#6FD08C' }
    }
}

function Invoke-OneShot([string]$id) {
    $a = $script:Actions[$id]
    if (-not $a) { return $false }
    if ($a.Kind -eq 'stop') { Invoke-EmergencyStop '停车按钮'; return $true }
    if (Test-NavActive) { Write-Log '! 视觉靠近正在执行；手动键已忽略，按空格或【停车】退出。' '#FFB86C'; return $false }
    if (-not (Test-CanSend)) { return $false }
    if ($a.Kind -eq 'speed') {
        $cur = $script:Telemetry.U
        if ($null -eq $cur) { Write-Log '! 还没收到 U=车速回传，请稍等。' '#FFB86C'; return $false }
        if ($a.Sign -gt 0 -and $cur -ge 70) { Write-Log '车速已到上限 70。' '#FFB86C'; return $false }
        if ($a.Sign -lt 0 -and $cur -le 25) { Write-Log '车速已到下限 25。' '#FFB86C'; return $false }
        if (Send-RawByte $a.Code $a.Name) {
            if ($cur + $a.Sign * 5 -gt 55) { Write-Log '! 车速超过 55 后麦轮易打滑，先低速确认动作。' '#FFB86C' }
            return $true
        }
        return $false
    }
    if ($a.Kind -eq 'reset') {
        Stop-ArmRepeat
        if (Send-RawByte $a.Code '机械臂复位（四轴回默认脉宽）') {
            Write-Log '复位命令已发；实际脉宽看 S= 回传：A1500 B2100 C2500 D1500。' '#8A93A0'
            return $true
        }
        return $false
    }
    if ($a.Kind -eq 'navcal') {
        Stop-ArmRepeat
        if ($script:ActiveIds.Count -gt 0) { Write-Log '! 先松开方向键并等车停稳，再记录视觉抓取位。' '#FFB86C'; return $false }
        if (Send-RawByte $a.Code '记录视觉抓取位目标（大小W和中心cx）') {
            Write-Log '标定命令已发。看视觉靠近状态是否显示“目标已记录”；E≠0 表示没记录成功。' '#8A93A0'
            return $true
        }
        return $false
    }
    if ($a.Kind -eq 'navstart') {
        Stop-ArmRepeat
        $script:ActiveIds = @{}
        if (Send-RawByte $a.Code '开始视觉靠近（固件先停车，再对中靠近）') {
            Write-Log '已发视觉靠近启动 V。先架空轮子确认：红块偏右时车应向让红块往画面中间移动的方向转；不对立即按空格停车。' '#FFB86C'
            return $true
        }
        return $false
    }
    if ($a.Kind -eq 'navgrasp') {
        Stop-ArmRepeat
        $script:ActiveIds = @{}
        if (Send-RawByte $a.Code '自动抓取（开爪到位→夹紧→抬起保持）') {
            Write-Log '已发自动抓取 G。到位状态4有效：开爪→D1850夹紧→C1800抬起→保持D1850，A2480/B1330/C2500三个同时下发并等3.0s→最后才D1500松爪。空格/停车中止后续步骤，已下发脉宽保持。' '#FFB86C'
            return $true
        }
        return $false
    }
    if ($a.Kind -eq 'navpick') {
        Stop-ArmRepeat
        $script:ActiveIds = @{}
        if (Send-RawByte $a.Code '一键靠近并抓取（H）：先L09视觉靠近，到位后自动L10夹紧抬起') {
            Write-Log '已发一键抓取 H。固件先视觉靠近停稳→开爪夹紧→抬起→A2480/B1330/C2500三个同时下发并等3.0s→最后才D1500松爪。空格/停车可中止后续动作；首次请随时准备停车。' '#FFB86C'
            return $true
        }
        return $false
    }
    if ($a.Kind -eq 'navscan') {
        Stop-ArmRepeat
        $script:ActiveIds = @{}
        if (Send-RawByte $a.Code '360°扫描找红块：慢慢转一圈，找到后自动对中靠近、抓取、转移到A2480/B1330/C2500并最后松爪') {
            Write-Log '已发360°扫描抓取 T。固件先慢速原地右转扫描，连续3帧看到红块→停车等滑行结束确认仍在视野→自动进入对中靠近→抓取→A2480/B1330/C2500同时转移→最后D1500松爪。一整圈没找到会状态19停车。空格/停车随时中止。' '#FFB86C'
            return $true
        }
        return $false
    }
    return $false
}

function Invoke-ArmTick {
    if (-not $script:HeldArmId) { Stop-ArmRepeat; return }
    $a = $script:Actions[$script:HeldArmId]
    if (-not (Test-LinkHealthy)) { Stop-ArmRepeat; return }
    if (-not (Test-ArmStepAllowed $a)) { Stop-ArmRepeat; return }
    if (-not (Send-RawByte $a.Code ($a.Name + '（连续点动）') -Quiet)) { Stop-ArmRepeat }
}

function Open-PoseDialog {
    Release-Everything '打开姿势窗口'
    Show-ArmPose
}

# ---------------------------------------------------------------- 界面事件（键盘）
function Handle-KeyDown($e) {
    try {
        $vk = [int]$e.KeyCode
        if ($vk -eq 27) { $e.SuppressKeyPress = $true; Invoke-EmergencyStop 'Esc'; $form.Close(); return }
        if ($e.Control -and $e.KeyCode -eq [System.Windows.Forms.Keys]::P) { $e.SuppressKeyPress = $true; Open-PoseDialog; return }
        if (-not ($script:KeyMap.ContainsKey($vk))) { return }
        $e.SuppressKeyPress = $true; $e.Handled = $true
        if ($script:KeysDown.ContainsKey($vk)) { return }
        $id = [string]$script:KeyMap[$vk]
        $script:KeysDown[$vk] = $id
        if ($script:Actions[$id].Kind -eq 'move' -or $script:Actions[$id].Kind -eq 'arm') { [void](Start-Action $id) }
        else { [void](Invoke-OneShot $id) }
    } catch { Write-Log ('x 按键处理异常：' + $_.Exception.Message) '#FF7B72' }
}

function Handle-KeyUp($e) {
    try {
        $vk = [int]$e.KeyCode
        if (-not $script:KeysDown.ContainsKey($vk)) { return }
        $id = [string]$script:KeysDown[$vk]
        $script:KeysDown.Remove($vk)
        Stop-Action $id
    } catch { Write-Log ('x 松键处理异常：' + $_.Exception.Message) '#FF7B72' }
}

# ---------------------------------------------------------------- 控件工厂
$script:Tip = New-Object System.Windows.Forms.ToolTip
$script:Tip.AutoPopDelay = 9000; $script:Tip.InitialDelay = 350; $script:Tip.ReshowDelay = 150

function New-Group([string]$text, [int]$x, [int]$y, [int]$w, [int]$h) {
    $g = New-Object System.Windows.Forms.GroupBox
    $g.Text = $text; $g.Location = P $x $y; $g.Size = S $w $h
    $g.Font = $FntBold; $g.ForeColor = C '#22303C'
    $form.Controls.Add($g)
    return $g
}

function New-Button {
    param($parent, [string]$text, [int]$x, [int]$y, [int]$w, [int]$h, [string]$style='normal', [string]$tip='')
    $b = [System.Activator]::CreateInstance($script:BtnType)
    $b.Text = $text; $b.Location = P $x $y; $b.Size = S $w $h
    $b.Font = $FntBold; $b.TabStop = $false; $b.FlatStyle = [System.Windows.Forms.FlatStyle]::Flat
    $b.Cursor = [System.Windows.Forms.Cursors]::Hand; $b.UseVisualStyleBackColor = $false
    switch ($style) {
        'primary' { $bg='#2C6FBB'; $fg='#FFFFFF'; $bd='#245C9E'; $hv='#3A82D2' }
        'danger'  { $bg='#C0392B'; $fg='#FFFFFF'; $bd='#962D22'; $hv='#D0483A' }
        'key'     { $bg='#E9EFF8'; $fg='#1B3A5C'; $bd='#B7C8DE'; $hv='#D8E4F4' }
        'warn'    { $bg='#FCEFD8'; $fg='#7A4E00'; $bd='#E0C79B'; $hv='#F7E2BB' }
        default   { $bg='#FFFFFF'; $fg='#22303C'; $bd='#C7CCD4'; $hv='#EEF2F7' }
    }
    $b.BackColor=C $bg; $b.ForeColor=C $fg
    $b.FlatAppearance.BorderColor=C $bd; $b.FlatAppearance.BorderSize=1
    $b.FlatAppearance.MouseOverBackColor=C $hv; $b.FlatAppearance.MouseDownBackColor=C $bd
    $parent.Controls.Add($b)
    if ($tip) { $script:Tip.SetToolTip($b, $tip) }
    return $b
}

function New-ActionButton {
    param($parent, [string]$id, [string]$text, [int]$x, [int]$y, [int]$w, [int]$h, [string]$style='normal', [string]$tip='')
    $a = $script:Actions[$id]
    $b = New-Button $parent $text $x $y $w $h $style $tip
    $b.Tag = $id
    if ($a.Kind -eq 'move' -or $a.Kind -eq 'arm') {
        $b.Add_MouseDown({ param($s, $e) try { if ($e.Button -eq [System.Windows.Forms.MouseButtons]::Left) { [void](Start-Action ([string]$s.Tag)) } } catch { Write-Log ('x 鼠标按下异常：' + $_.Exception.Message) '#FF7B72' } })
        $b.Add_MouseUp({ param($s, $e) try { if ($e.Button -eq [System.Windows.Forms.MouseButtons]::Left) { Stop-Action ([string]$s.Tag) } } catch { Write-Log ('x 鼠标松开异常：' + $_.Exception.Message) '#FF7B72' } })
    } else {
        $b.Add_Click({ param($s, $e) try { [void](Invoke-OneShot ([string]$s.Tag)) } catch { Write-Log ('x 按钮异常：' + $_.Exception.Message) '#FF7B72' } })
    }
    return $b
}

# ---------------------------------------------------------------- 主窗体
$form = New-Object System.Windows.Forms.Form
$form.Text = '麦克纳姆轮小车 · 图形上位机（通信修复版）'
$form.ClientSize = S 1180 720
$form.StartPosition = [System.Windows.Forms.FormStartPosition]::CenterScreen
$form.FormBorderStyle = [System.Windows.Forms.FormBorderStyle]::FixedSingle
$form.MaximizeBox = $false
$form.BackColor = C '#F2F4F8'
$form.Font = $FntBase
$form.KeyPreview = $true
$form.AutoScaleMode = [System.Windows.Forms.AutoScaleMode]::None

$accent = New-Object System.Windows.Forms.Panel
$accent.Location=P 0 0; $accent.Size=S 1180 4; $accent.BackColor=C '#2C6FBB'; $form.Controls.Add($accent)

$lbPort = New-Object System.Windows.Forms.Label
$lbPort.Text='串口'; $lbPort.Location=P 16 21; $lbPort.Size=S 42 20; $form.Controls.Add($lbPort)
$script:CbPort = New-Object System.Windows.Forms.ComboBox
$script:CbPort.Location=P 58 17; $script:CbPort.Size=S 188 24
$script:CbPort.DropDownStyle=[System.Windows.Forms.ComboBoxStyle]::DropDownList; $script:CbPort.Font=$FntBase; $form.Controls.Add($script:CbPort)
$script:BtnRefresh = New-Button $form '刷新' 254 15 62 26 'normal' '重新扫描串口'
$script:BtnConn = New-Button $form '连接' 322 15 82 26 'primary' '只打开串口；有效回传出现前不发任何动作命令'
$script:LedPanel = New-Object System.Windows.Forms.Panel
$script:LedPanel.Location=P 420 22; $script:LedPanel.Size=S 12 12; $script:LedPanel.BackColor=C '#9AA5B1'; $form.Controls.Add($script:LedPanel)
$script:LblConn = New-Object System.Windows.Forms.Label
$script:LblConn.Text='未连接'; $script:LblConn.Location=P 440 18; $script:LblConn.Size=S 330 24; $script:LblConn.ForeColor=C '#6B7684'; $form.Controls.Add($script:LblConn)
$script:CbHold = New-Object System.Windows.Forms.CheckBox
$script:CbHold.Text='方向键按住才动（松手停）'; $script:CbHold.Location=P 772 18; $script:CbHold.Size=S 250 24
$script:CbHold.Font=$FntSmall; $script:CbHold.Checked=$true; $script:CbHold.Cursor=[System.Windows.Forms.Cursors]::Hand; $form.Controls.Add($script:CbHold)
$script:Tip.SetToolTip($script:CbHold, '勾选：底盘按住才动，松手发 0 停车（推荐）。不勾选：底盘按一下保持，按空格或【停车】才停。机械臂无论是否勾选都是按住连续点动、松手停。')
$script:BtnPose = New-Button $form '机械臂姿势  Ctrl+P' 1034 15 130 26 'normal' '打开机械臂姿势记录（绝对脉宽）'
$script:BtnPose.Font=$FntSmall

$sep = New-Object System.Windows.Forms.Panel
$sep.Location=P 12 52; $sep.Size=S 1156 1; $sep.BackColor=C '#D5DAE2'; $form.Controls.Add($sep)

# ① 底盘
$gChassis = New-Group '① 底盘    按住才动，松手停；空格随时停车' 12 62 600 174
[void](New-ActionButton $gChassis 'fwd' 'W   前进' 235 26 128 42 'primary' '按住：前进；松开：停车。固件命令 F。')
[void](New-ActionButton $gChassis 'left' 'A   左平移' 92 80 128 42 'key' '按住：左平移；松开：停车。固件命令 L。')
[void](New-ActionButton $gChassis 'back' 'S   后退' 235 80 128 42 'key' '按住：后退；松开：停车。固件命令 B。')
[void](New-ActionButton $gChassis 'right' 'D   右平移' 378 80 128 42 'key' '按住：右平移；松开：停车。固件命令 R。')
[void](New-ActionButton $gChassis 'lcircle' 'Q   左转圈' 92 130 128 34 'key' '按住：原地左转；松开：停车。固件命令 Q。')
[void](New-ActionButton $gChassis 'stop' '空格   停车' 235 130 128 34 'danger' '发送停车命令 0；无论是否收到回传都会尝试发。')
[void](New-ActionButton $gChassis 'rcircle' 'E   右转圈' 378 130 128 34 'key' '按住：原地右转；松开：停车。固件命令 E。')

# ② 车速
$gSpeed = New-Group '② 车速设置    + / − 每次 5（范围 25~70，上电 25）' 12 246 600 88
[void](New-ActionButton $gSpeed 'spd_dn' '−5   ( - )' 22 28 150 42 'normal' '降低车速设置 5；最小 25。实际设置值看右侧 U= 回传。')
[void](New-ActionButton $gSpeed 'spd_up' '+5   ( + )' 182 28 150 42 'normal' '提高车速设置 5；最大 70。建议先用 25 测试。')
$lbSpeedTip = New-Object System.Windows.Forms.Label
$lbSpeedTip.Text="只影响之后发送的方向命令；`r`n超过 55 易打滑，建议先低速。"
$lbSpeedTip.Location=P 350 24; $lbSpeedTip.Size=S 235 48; $lbSpeedTip.Font=$FntSmall; $lbSpeedTip.ForeColor=C '#6B7684'; $gSpeed.Controls.Add($lbSpeedTip)

# ③ 机械臂
$gArm = New-Group '③ 机械臂点动    按住连续走（每步 ±20μs），松手停' 12 344 600 190
[void](New-ActionButton $gArm 'a_minus' '1   A 轴 −' 18 28 130 40 'normal' '向下点动 A 轴，每次 -20us；当前实际脉宽看右侧 S=。')
[void](New-ActionButton $gArm 'a_plus' '2   A 轴 +' 160 28 130 40 'normal' '向上点动 A 轴，每次 +20us。')
[void](New-ActionButton $gArm 'b_minus' '3   B 轴 −' 302 28 130 40 'normal' '向下点动 B 轴，每次 -20us。')
[void](New-ActionButton $gArm 'b_plus' '4   B 轴 +' 444 28 130 40 'normal' '向上点动 B 轴，每次 +20us。')
[void](New-ActionButton $gArm 'c_plus' '5   C 轴 +' 18 78 130 40 'normal' '向上点动 C 轴，每次 +20us。')
[void](New-ActionButton $gArm 'c_minus' '6   C 轴 −' 160 78 130 40 'normal' '向下点动 C 轴，每次 -20us。')
[void](New-ActionButton $gArm 'd_minus' '7   D 轴 −' 302 78 130 40 'normal' '夹爪 D 轴 -20us（900~1900）。')
[void](New-ActionButton $gArm 'd_plus' '8   D 轴 +' 444 78 130 40 'normal' '夹爪 D 轴 +20us（900~1900）。')
[void](New-ActionButton $gArm 'arm_reset' 'R   四轴复位' 160 130 160 40 'warn' '发送 m，四轴回默认脉宽。')
$lbArmTip = New-Object System.Windows.Forms.Label
$lbArmTip.Text="每一步以 S= 回传为准。`r`n舵机须独立 5V，供电不足会复位。"
$lbArmTip.Location=P 330 128; $lbArmTip.Size=S 255 44; $lbArmTip.Font=$FntSmall; $lbArmTip.ForeColor=C '#6B7684'; $gArm.Controls.Add($lbArmTip)

# ④ 视觉靠近（L09）
$gVision = New-Group '④ 视觉靠近与抓取    ④正前方一键 · ⑤先扫描360°找到再靠近抓取放置' 12 536 600 154
[void](New-ActionButton $gVision 'vis_cal' '① 记录抓取位 (v)' 12 22 180 34 'warn' '先把车手动开到机械臂能抓红块的位置→按空格停车→等约1秒→点这里。固件记录当前红块W/cx作为停止目标。')
[void](New-ActionButton $gVision 'vis_start' '② 仅靠近 (V)' 200 22 150 34 'key' '只执行L09视觉靠近并停车，不会自动抓取。先确认状态已记录目标。空格/停车可中止。')
[void](New-ActionButton $gVision 'stop' '停车 / 中止' 358 22 132 34 'danger' '发0：无论手动、视觉靠近还是自动抓取，立即停车并中止后续动作。')
$script:LblNav = New-Object System.Windows.Forms.Label
$script:LblNav.Text='视觉靠近：等待 STM32 回传状态'
$script:LblNav.Location=P 14 106; $script:LblNav.Size=S 574 40; $script:LblNav.Font=$FntSmall; $script:LblNav.ForeColor=C '#4B6478'; $gVision.Controls.Add($script:LblNav)
$script:BtnGrasp = New-ActionButton $gVision 'grasp_auto' '③ 仅抓取 (G)' 12 62 170 38 'key' '仅当N=4已到位可用：固件把臂摆到A1500 B900 C2010 D1500打开→等1.2s→D1850夹紧→等0.9s→A1500 B900 C1800 D1850抬起→保持。抬起脉宽是暂定值，首次请托住确认。'
$script:BtnGrasp.Enabled = $false
$script:BtnPick = New-ActionButton $gVision 'auto_pick' '④ 一键靠近抓取 (H)' 190 62 236 38 'primary' '先标定①并退远。点一次：L09视觉靠近到位→L10打开→夹紧→抬起→A2480/B1330/C2500同时转移→等3s后最后才D1500松爪。空格/停车随时中止后续动作。'
$script:BtnPick.Enabled = $false
$script:BtnScan = New-ActionButton $gVision 'scan_pick' '⑤ 扫描抓取 (T)' 432 62 156 38 'warn' '红块不在正前方时用：先原地慢速扫描360°找红块，连续3帧看到→停车等滑行结束确认→自动对中靠近→抓取→转移到A2480/B1330/C2500→最后才D1500松爪。一整圈没找到自动停车。'
$script:BtnScan.Enabled = $false

# 右侧：真实回传
$gStatus = New-Group '状态   只显示 STM32 真正回传的内容' 624 62 556 196
$script:LblLive = New-Object System.Windows.Forms.Label
$script:LblLive.Text='未连接。'
$script:LblLive.Location=P 16 28; $script:LblLive.Size=S 524 108; $script:LblLive.Font=$FntMid; $script:LblLive.ForeColor=C '#1D6B8A'; $gStatus.Controls.Add($script:LblLive)
$script:LblCount = New-Object System.Windows.Forms.Label
$script:LblCount.Text='已发 0 个命令/帧   ·   已收 0 字节   ·   有效回传 0 行'
$script:LblCount.Location=P 16 152; $script:LblCount.Size=S 524 24; $script:LblCount.Font=$FntSmall; $script:LblCount.ForeColor=C '#6B7684'; $gStatus.Controls.Add($script:LblCount)

$gNote = New-Group '这版界面的边界（不再假装支持）' 624 268 556 100
$lbNote = New-Object System.Windows.Forms.Label
$lbNote.Text="④用于红块在正前方：一键靠近抓取；⑤用于红块在侧面/后面：先原地扫描360°找到再一键抓取放置。`r`n扫描中连续3帧看到红块才停；停稳后若目标转出视野会继续扫剩余角度，一圈没找到停状态19。`r`n夹爪仍D1850保持到A2480/B1330/C2500同时转移结束才最后松开。"
$lbNote.Location=P 14 26; $lbNote.Size=S 528 64; $lbNote.Font=$FntSmall; $lbNote.ForeColor=C '#6B7684'; $gNote.Controls.Add($lbNote)

$gLog = New-Group '运行日志' 624 378 556 312
$script:Rtb = New-Object System.Windows.Forms.RichTextBox
$script:Rtb.Location=P 10 24; $script:Rtb.Size=S 536 278; $script:Rtb.ReadOnly=$true; $script:Rtb.BorderStyle=[System.Windows.Forms.BorderStyle]::None
$script:Rtb.BackColor=C '#1E232B'; $script:Rtb.ForeColor=C '#D4D4D4'; $script:Rtb.Font=$FntMono
$script:Rtb.WordWrap=$true; $script:Rtb.DetectUrls=$false; $script:Rtb.HideSelection=$false
$script:Rtb.ScrollBars=[System.Windows.Forms.RichTextBoxScrollBars]::Vertical; $gLog.Controls.Add($script:Rtb)

$lbFoot = New-Object System.Windows.Forms.Label
$lbFoot.Text='键盘：W/A/S/D 移动 · Q/E 转向 · 空格 停车/中止 · 1~8 点动 · R 复位 · +/− 车速 · Ctrl+P 姿势 · 标定①后④正前方/⑤扫描360°抓取'
$lbFoot.Location=P 14 698; $lbFoot.Size=S 1150 20; $lbFoot.Font=$FntSmall; $lbFoot.ForeColor=C '#7A8492'; $form.Controls.Add($lbFoot)

# ---------------------------------------------------------------- 定时器 / 绑定
$script:ArmTimer = New-Object System.Windows.Forms.Timer
$script:ArmTimer.Interval = 120
$script:ArmTimer.Add_Tick({ try { Invoke-ArmTick } catch { Write-Log ('x 机械臂定时异常：' + $_.Exception.Message) '#FF7B72'; Stop-ArmRepeat } })
$script:UiTimer = New-Object System.Windows.Forms.Timer
$script:UiTimer.Interval = 80
$script:UiTimer.Add_Tick({ try { Tick-Serial } catch { Write-Log ('x 定时器异常：' + $_.Exception.Message) '#FF7B72' } })

$script:Ready = $true
$script:BtnRefresh.Add_Click({ try { Refresh-Ports } catch { Write-Log ('x ' + $_.Exception.Message) '#FF7B72' } })
$script:BtnConn.Add_Click({ try { if ($script:Sp -and $script:Sp.IsOpen) { Disconnect-Port } else { Connect-Port } } catch { Write-Log ('x ' + $_.Exception.Message) '#FF7B72' } })
$script:BtnPose.Add_Click({ try { Open-PoseDialog } catch { Write-Log ('x 姿势窗口异常：' + $_.Exception.Message) '#FF7B72' } })
$script:CbPort.Add_SelectedIndexChanged({ $form.ActiveControl = $null })
$script:CbHold.Add_CheckedChanged({
    try {
        $form.ActiveControl=$null
        if (-not $script:Ready) { return }
        if ($script:CbHold.Checked) { Write-Log '控制方式：方向按住才动，松手发 0 停车。' '#7FB8FF' }
        else { Write-Log '控制方式：方向按一下保持，必须按空格/停车才停（注意别让车跑飞）。' '#FFB86C' }
    } catch { }
})
$form.Add_KeyDown({ param($s,$e) Handle-KeyDown $e })
$form.Add_KeyUp({ param($s,$e) Handle-KeyUp $e })
$form.Add_Deactivate({ try { Release-Everything '窗口失去焦点' } catch { } })
$form.Add_FormClosing({
    try { Stop-ArmRepeat; $script:UiTimer.Stop(); Disconnect-Port } catch { }
})
$form.Add_Shown({
    try {
        $script:UiTimer.Start()
        $form.ActiveControl=$null
        Write-Log '图形上位机已启动（固件协议 v2）：底盘/机械臂用 ASCII 单字节，绝对脉宽用 11 06 轴 低 高 12 23。' '#8A93A0'
        Refresh-Ports
        $car = @($script:Ports | Where-Object { $_.IsCar })
        if ($car.Count -gt 0) {
            $script:CbPort.Text = Get-PortLabel $car[0]
            Write-Log ('检测到小车蓝牙口 ' + $car[0].Port + '，只打开串口；先等有效回传，不自动发动作。') '#7FB8FF'
            Connect-Port
        } elseif ($script:Ports.Count -eq 1) {
            $script:CbPort.SelectedIndex=0
            Connect-Port
        } elseif ($script:Ports.Count -eq 0) {
            Write-Log '没找到串口。确认小车通电、HC-05 已配对后点【刷新】。' '#FFB86C'
        } else {
            Write-Log '有多个串口：请选带 * 小车蓝牙 的口，再点【连接】。' '#FFB86C'
        }
    } catch { Write-Log ('x 初始化异常：' + $_.Exception.Message) '#FF7B72' }
})

# ---------------------------------------------------------------- 连接 / 断开
function Connect-Port {
    if ($script:Sp -and $script:Sp.IsOpen) { return }
    $port = Get-SelectedPort
    if (-not $port) { Write-Log 'x 请先选串口（可点刷新）。' '#FFB86C'; return }
    $sp = $null
    try {
        $sp = New-Object System.IO.Ports.SerialPort
        $sp.PortName=$port; $sp.BaudRate=$script:BaudRate; $sp.Parity=[System.IO.Ports.Parity]::None
        $sp.DataBits=8; $sp.StopBits=[System.IO.Ports.StopBits]::One; $sp.Handshake=[System.IO.Ports.Handshake]::None
        $sp.ReadTimeout=300; $sp.WriteTimeout=2000; $sp.Encoding=[System.Text.Encoding]::ASCII
        $sp.Open(); $sp.DiscardInBuffer()
        $script:Sp=$sp
    } catch {
        try { if ($sp) { $sp.Dispose() } } catch { }
        $script:Sp=$null
        $msg=$_.Exception.GetBaseException().Message
        Write-Log ('x 打开 ' + $port + ' 失败：' + $msg) '#FF7B72'
        if ($msg -match '拒绝|denied') { Write-Log '  串口可能被占用：关掉另一个上位机/串口助手再试。' '#FFB86C' }
        elseif ($msg -match '超时|timeout|semaphore') { Write-Log '  蓝牙没建链：确认小车已通电、手机蓝牙已关、距离近，再连接。' '#FFB86C' }
        else { Write-Log '  确认选了小车口的 COM，蓝牙配对正常。' '#FFB86C' }
        Update-LinkUi; return
    }
    $script:OpenedPort=$port
    $script:TxFrames=0; $script:RxBytes=0; $script:ValidLines=0; $script:RxText=''
    $script:LastValidRx=$null; $script:WasHealthy=$false
    $script:Telemetry=@{ T=$null; A=$null; O=$null; D=$null; U=$null; S=$null; V=$null; C=$null; X=$null; Y=$null; W=$null; H=$null; NavState=$null; NavW=$null; NavTw=$null; NavX=$null; NavTx=$null; NavRetry=$null; NavCal=$null; NavErr=$null }
    $script:ServoPulse=$null; $script:HeldArmId=$null; $script:ActiveIds=@{}; $script:KeysDown=@{}
    Write-Log ('OK 已打开串口 ' + $port + '（115200 8N1）。等待 STM32 周期回传，最多 1.6 秒...') '#6FD08C'
    $deadline=(Get-Date).AddMilliseconds(1600)
    while ((Get-Date) -lt $deadline) {
        Pump-Serial
        if (Test-LinkHealthy) { break }
        Start-Sleep -Milliseconds 50
    }
    $healthy=Test-LinkHealthy
    if ($healthy) {
        $script:WasHealthy=$true
        Write-Log ('OK 已收到 STM32 的有效回传（' + $script:OpenedPort + '）；U/S/T/V 开始更新，可以操作。') '#6FD08C'
    } else {
        Write-Log '! 串口虽然打开了，但 1.6 秒内没收到有效回传。不能确认固件匹配；动作命令已暂停。检查：是否烧了本次最新固件、是否按了 RST、是否选对 COM、HC-05 是不是假连接。' '#FFB86C'
    }
    Update-LinkUi; Update-LiveView; Update-Counts
}

function Disconnect-Port {
    Stop-ArmRepeat
    $script:ActiveIds=@{}; $script:KeysDown=@{}
    $wasOpen=($script:Sp -and $script:Sp.IsOpen)
    if ($wasOpen) {
        try {
            $stop=[byte[]]@(0x30)
            $script:Sp.Write($stop,0,1)
            $script:TxFrames++
        } catch { }
        try { $script:Sp.Close() } catch { }
    }
    if ($script:Sp) { try { $script:Sp.Dispose() } catch { } }
    $script:Sp=$null; $script:OpenedPort=''; $script:WasHealthy=$false; $script:LastValidRx=$null; $script:RxText=''
    if ($wasOpen) { Write-Log '串口已关闭；关闭前已尝试发送停车 0。' '#8A93A0' }
    Update-LinkUi
    if ($script:Ready) { Update-LiveView; Update-Counts }
}

# ---------------------------------------------------------------- 机械臂姿势记录
if (Test-Path -LiteralPath $script:PosePath) {
    try {
        $raw=Get-Content -LiteralPath $script:PosePath -Raw -Encoding UTF8 | ConvertFrom-Json
        if ($raw) { $script:PoseList=@($raw) }
    } catch { $script:PoseList=@() }
}
$script:PoseBoxes=@()
$script:PoseListBox=$null

function Save-PoseList {
    try {
        if ($script:PoseList.Count -eq 0) { [System.IO.File]::WriteAllText($script:PosePath, '[]', (New-Object System.Text.UTF8Encoding($true))) }
        else { $script:PoseList | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $script:PosePath -Encoding UTF8 }
    } catch { Write-Log ('x 姿势保存失败：' + $_.Exception.Message) '#FF7B72' }
}

function Send-ServoPulse([int]$axis, [int]$us) {
    if (-not ($script:Sp -and $script:Sp.IsOpen)) { Write-Log 'x 串口未连接，脉宽未发送。' '#FFB86C'; return $false }
    try {
        $b=New-PulseFrame $axis $us
        $script:Sp.Write($b,0,$b.Length)
        $script:TxFrames++
        Write-Log ('→ 绝对脉宽 ' + $script:AxisNames[$axis] + '轴 ' + $us + 'us   [' + (Format-Hex $b) + ']') '#9ECBFF'
        Update-Counts
        return $true
    } catch {
        Write-Log ('x 脉宽发送失败：' + $_.Exception.GetBaseException().Message) '#FF7B72'
        return $false
    }
}

function Show-ArmPose {
    Stop-ArmRepeat
    $dlg=New-Object System.Windows.Forms.Form
    $dlg.Text='机械臂姿势记录（绝对脉宽）'; $dlg.ClientSize=S 610 458; $dlg.StartPosition='CenterParent'
    $dlg.FormBorderStyle=[System.Windows.Forms.FormBorderStyle]::FixedDialog; $dlg.MaximizeBox=$false; $dlg.MinimizeBox=$false
    $dlg.Font=$FntBold; $dlg.BackColor=C '#F2F4F8'
    $names=@('A 轴（底座，500~2500）','B 轴（大臂，500~2500）','C 轴（小臂，500~2500）','D 轴（夹爪，900~1900）')
    $script:PoseBoxes=@()
    for ($i=0; $i -lt 4; $i++) {
        $lab=New-Object System.Windows.Forms.Label
        $lab.Text=$names[$i]; $lab.Location=P 16 (20+$i*36); $lab.Size=S 245 24; $dlg.Controls.Add($lab)
        $n=New-Object System.Windows.Forms.NumericUpDown
        $n.Location=P 270 (18+$i*36); $n.Size=S 100 26; $n.Minimum=500; $n.Maximum=2500; $n.Increment=10
        if ($i -eq 3) { $n.Minimum=900; $n.Maximum=1900 }
        $def=@(1500,2100,2500,1500)[$i]
        if ($script:ServoPulse -and $script:ServoPulse.Count -eq 4) { $n.Value=[int]$script:ServoPulse[$i] } else { $n.Value=[int]$def }
        $dlg.Controls.Add($n); $script:PoseBoxes += $n
    }
    $script:LblPoseNow=New-Object System.Windows.Forms.Label
    $script:LblPoseNow.Location=P 390 20; $script:LblPoseNow.Size=S 204 102; $script:LblPoseNow.Font=$FntSmall; $script:LblPoseNow.ForeColor=C '#6B7684'
    $script:LblPoseNow.Text="上方是准备下发的目标值。`r`n是否到位以主窗口 S= 回传为准。`r`n当前回传：" + $(if ($script:ServoPulse) { ($script:ServoPulse -join ',') } else { '等待中' })
    $dlg.Controls.Add($script:LblPoseNow)

    $btnSend=New-Object System.Windows.Forms.Button
    $btnSend.Text='下发全部'; $btnSend.Location=P 270 168; $btnSend.Size=S 130 32; $btnSend.BackColor=C '#2C6FBB'; $btnSend.ForeColor=C '#FFFFFF'; $btnSend.FlatStyle='Flat'; $dlg.Controls.Add($btnSend)
    $btnSend.Add_Click({
        $ok=$true
        for ($j=0; $j -lt 4; $j++) { $sent=Send-ServoPulse ($j+1) ([int]$script:PoseBoxes[$j].Value); if (-not $sent) { $ok=$false } }
        if ($ok) { [void][System.Windows.Forms.MessageBox]::Show($dlg, "四轴脉宽帧已写入串口。`r`n请回主窗口/此窗口核对 S= 回传，确认舵机实际收到。", '已发送') }
    })

    $btnRec=New-Object System.Windows.Forms.Button
    $btnRec.Text='记录为姿势'; $btnRec.Location=P 418 168; $btnRec.Size=S 130 32; $dlg.Controls.Add($btnRec)
    $btnRec.Add_Click({
        $name='姿势'+($script:PoseList.Count+1)
        $it=[pscustomobject]@{Name=$name;A=[int]$script:PoseBoxes[0].Value;B=[int]$script:PoseBoxes[1].Value;C=[int]$script:PoseBoxes[2].Value;D=[int]$script:PoseBoxes[3].Value}
        $script:PoseList=@($script:PoseList)+$it
        [void]$script:PoseListBox.Items.Add(('{0}   A{1} B{2} C{3} D{4}' -f $it.Name,$it.A,$it.B,$it.C,$it.D))
        Save-PoseList
    })

    $btnPlay=New-Object System.Windows.Forms.Button
    $btnPlay.Text='播放选中'; $btnPlay.Location=P 16 168; $btnPlay.Size=S 130 32; $btnPlay.ForeColor=C '#1D6B3A'; $dlg.Controls.Add($btnPlay)
    $script:BtnPosePlay=$btnPlay
    $script:PoseDialog=$dlg
    $btnPlay.Add_Click({
        $ix=$script:PoseListBox.SelectedIndex
        if ($ix -lt 0 -or $ix -ge $script:PoseList.Count) { [void][System.Windows.Forms.MessageBox]::Show($dlg,'先在列表里选一个姿势'); return }
        if (-not ($script:Sp -and $script:Sp.IsOpen)) { [void][System.Windows.Forms.MessageBox]::Show($dlg,'串口未连接'); return }
        $p=$script:PoseList[$ix]
        $script:PoseBoxes[0].Value=[int]$p.A; $script:PoseBoxes[1].Value=[int]$p.B; $script:PoseBoxes[2].Value=[int]$p.C; $script:PoseBoxes[3].Value=[int]$p.D
        $ok1=Send-ServoPulse 1 ([int]$p.A); Start-Sleep -Milliseconds 150
        $ok2=Send-ServoPulse 2 ([int]$p.B); Start-Sleep -Milliseconds 150
        $ok3=Send-ServoPulse 3 ([int]$p.C); Start-Sleep -Milliseconds 150
        $ok4=Send-ServoPulse 4 ([int]$p.D)
        if (-not ($ok1 -and $ok2 -and $ok3 -and $ok4)) { Write-Log 'x 有脉宽帧写入失败，请检查连接。' '#FF7B72' }
    })

    $btnDel=New-Object System.Windows.Forms.Button
    $btnDel.Text='删除选中'; $btnDel.Location=P 418 210; $btnDel.Size=S 130 30; $dlg.Controls.Add($btnDel)
    $script:PoseListBox=New-Object System.Windows.Forms.ListBox
    $script:PoseListBox.Location=P 16 256; $script:PoseListBox.Size=S 578 186; $dlg.Controls.Add($script:PoseListBox)
    foreach ($p in $script:PoseList) { [void]$script:PoseListBox.Items.Add(('{0}   A{1} B{2} C{3} D{4}' -f $p.Name,$p.A,$p.B,$p.C,$p.D)) }
    $btnDel.Add_Click({
        $ix=$script:PoseListBox.SelectedIndex
        if ($ix -lt 0 -or $ix -ge $script:PoseList.Count) { return }
        $new=@()
        for ($j=0; $j -lt $script:PoseList.Count; $j++) { if ($j -ne $ix) { $new += $script:PoseList[$j] } }
        $script:PoseList=$new
        $script:PoseListBox.Items.RemoveAt($ix)
        Save-PoseList
    })
    $script:PoseListBox.Add_DoubleClick({
        $ix=$script:PoseListBox.SelectedIndex
        if ($ix -lt 0 -or $ix -ge $script:PoseList.Count) { return }
        $p=$script:PoseList[$ix]
        $script:PoseBoxes[0].Value=[int]$p.A; $script:PoseBoxes[1].Value=[int]$p.B; $script:PoseBoxes[2].Value=[int]$p.C; $script:PoseBoxes[3].Value=[int]$p.D
    })
    [void]$dlg.ShowDialog($form)
}

# ---------------------------------------------------------------- 自检（不开串口、不发任何数据）
if ($SelfTest) {
    $bad=New-Object System.Collections.ArrayList
    $expect=@{ fwd=0x46; back=0x42; left=0x4C; right=0x52; lcircle=0x51; rcircle=0x45; stop=0x30; spd_up=0x2B; spd_dn=0x2D; a_minus=0x71; a_plus=0x77; b_minus=0x65; b_plus=0x72; c_plus=0x79; c_minus=0x74; d_minus=0x75; d_plus=0x69; arm_reset=0x6D; vis_cal=0x76; vis_start=0x56; grasp_auto=0x47; auto_pick=0x48; scan_pick=0x54 }
    foreach ($k in $expect.Keys) {
        if (-not $script:Actions.ContainsKey($k)) { [void]$bad.Add('missing action '+$k); continue }
        if ([int]$script:Actions[$k].Code -ne [int]$expect[$k]) { [void]$bad.Add('bad code '+$k) }
    }
    foreach ($k in @('W','A','S','D','Q','E','R')) { if (-not $script:KeyMap.ContainsValue(@{W='fwd';A='left';S='back';D='right';Q='lcircle';E='rcircle';R='arm_reset'}[$k])) { [void]$bad.Add('missing key '+$k) } }
    if (-not $script:KeyMap.ContainsKey(32) -or $script:KeyMap[32] -ne 'stop') { [void]$bad.Add('missing Space stop') }
    $f=New-PulseFrame 1 1600
    if ((Format-Hex $f) -ne '11 06 A1 40 06 12 23') { [void]$bad.Add('pulse frame 1600 mismatch '+ (Format-Hex $f)) }
    $f=New-PulseFrame 2 2100
    if ((Format-Hex $f) -ne '11 06 A2 34 08 12 23') { [void]$bad.Add('pulse frame 2100 mismatch '+ (Format-Hex $f)) }
    foreach ($id in @('arm_stop')) { if ($script:Actions.ContainsKey($id)) { [void]$bad.Add('obsolete action present '+$id) } }
    if ($bad.Count -gt 0) { Write-Host ('selftest: FAIL ' + ($bad -join '; ')); try{$form.Dispose()}catch{}; exit 1 }
    Write-Host ('selftest: OK actions={0} keys={1} controls={2} maxSpeed=70 speedStep=5 armStepUs=20' -f $script:Actions.Count,$script:KeyMap.Count,$form.Controls.Count)
    try{$form.Dispose()}catch{}
    exit 0
}

[void][System.Windows.Forms.Application]::Run($form)
