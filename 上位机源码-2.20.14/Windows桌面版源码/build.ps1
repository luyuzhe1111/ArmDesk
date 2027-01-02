param(
    [string]$Page = (Join-Path $PSScriptRoot '..\ArmDesk.html'),
    [string]$Destination = (Join-Path $PSScriptRoot 'dist')
)
$ErrorActionPreference='Stop'
$encoding=New-Object System.Text.UTF8Encoding($false)
$compiler=Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
if (!(Test-Path -LiteralPath $compiler)) {throw 'Missing .NET Framework 4.x compiler'}
$source=(Resolve-Path -LiteralPath $Page).Path
$outDir=[IO.Path]::GetFullPath($Destination)
[void][IO.Directory]::CreateDirectory($outDir)
$binary=Join-Path $outDir 'ArmDesk.exe'
$assets=Join-Path $outDir 'obj'
[void][IO.Directory]::CreateDirectory($assets)
$lib=Join-Path $PSScriptRoot 'lib'
$hashes=@{
 'Microsoft.Web.WebView2.Core.dll'='E0D7CE1A7CD11F5BA3CA15986EEF8FEE405B40B72AA69D0FA98030BAA910B9E7'
 'Microsoft.Web.WebView2.WinForms.dll'='8427511721A4CB7ADA8D0E4466A46EF34106A20F9DFDF51F3FF0B12D969EC494'
 'WebView2Loader.dll'='AAB9CEDC175F7C4173A864E4D8B5708CCDE7A2BD5FD07EA7365E85944E6AAFF3'
}
$opts=@('/nologo','/target:winexe','/platform:x64','/codepage:65001','/optimize+','/debug-','/r:System.dll','/r:System.Core.dll','/r:Microsoft.CSharp.dll','/r:System.Windows.Forms.dll','/r:System.Drawing.dll',"/out:$binary","/win32icon:$PSScriptRoot\ArmDesk.ico","/win32manifest:$PSScriptRoot\app.manifest")
foreach($file in $hashes.Keys) {
    $dll=Join-Path $lib $file
    if ((Get-FileHash -LiteralPath $dll -Algorithm SHA256).Hash -ne $hashes[$file]) {throw "Invalid SDK binary $dll"}
    $opts+="/resource:$dll,$file"
    if ($file.StartsWith('Microsoft.')) { $opts+="/reference:$dll" }
}
$pageText=[IO.File]::ReadAllText($source,$encoding)
if($pageText -notmatch '<title>ArmDesk (\d+\.\d+(?:\.\d+)?)'){throw 'Missing ArmDesk version in page title'}
$version=$Matches[1]
$fileVersion=if ($version.Split('.').Count -eq 3) {"$version.0"} else {"$version.0.0"}
$hash=(Get-FileHash -LiteralPath $source).Hash
$metadata=@"
using System.Reflection;
[assembly: AssemblyVersion("$fileVersion")]
[assembly: AssemblyFileVersion("$fileVersion")]
[assembly: AssemblyInformationalVersion("$version")]
namespace ArmDesk {
  internal static class Build {
    internal const string Caption="ArmDesk $version   ·   PC12 / PD2 机械臂联调";
    internal const string PageHash="$hash";
  }
}
"@
[IO.File]::WriteAllText("$assets\Build.cs",$metadata,$encoding)
$bridge=[IO.File]::ReadAllText("$PSScriptRoot\bridge.js",$encoding)
$licenses=[Net.WebUtility]::HtmlEncode([IO.File]::ReadAllText("$lib\LICENSE.txt") + [Environment]::NewLine + [IO.File]::ReadAllText("$lib\NOTICE.txt"))
$about=@"
<dialog id="appAbout" style="width:min(560px,90vw)">
<div class="between"><h2>ArmDesk $version</h2><button class="a" onclick="document.getElementById('appAbout').close()">完成</button></div>
<p style="font-size:14px;margin:12px 0">Windows 桌面版 · x64<br>本机独立保存设置。导出方案、路线或测量记录后，可在其他电脑上导入。<br>运行环境为 Microsoft Edge WebView2。串口连接使用 Windows COM 端口。</p>
<details><summary style="cursor:pointer;color:#0070df">WebView2 SDK 许可与声明</summary>
<pre style="white-space:pre-wrap;word-break:break-word;max-height:35vh;overflow:auto;font-size:11px;line-height:1.5">$licenses</pre></details>
</dialog>
"@
if(!$pageText.Contains('</head>') -or !$pageText.Contains('</body>') -or !$pageText.Contains('navigator.serial.requestPort()')){throw 'Unexpected HTML. Review the desktop integration.'}
$pageText=$pageText.Replace('</head>',"<script>$bridge</script></head>").Replace('</body>',"$about</body>")
$pageText=$pageText.Replace('<small>工训调试台</small>','<small style="cursor:pointer;white-space:nowrap;letter-spacing:0" role="button" tabindex="0" title="关于 ArmDesk" onclick="document.getElementById(''appAbout'').showModal()" onkeydown="if(event.key===''Enter'')this.click()">Windows 桌面版</small>')
$pageText=$pageText.Replace('请用桌面版 Edge 或 Chrome 直接打开此文件，当前浏览器不支持 Web Serial。','桌面串口组件未就绪，请重新打开 ArmDesk。')
$pageText=$pageText.Replace('请在桌面 Chrome 或 Edge 中启用图形加速后重新打开。','请检查显卡驱动及 WebView2 图形加速后重新打开。')
[IO.File]::WriteAllText("$assets\desktop.html",$pageText,$encoding)
$opts+="/resource:$assets\desktop.html,ArmDesk.html"
$opts+=@("$assets\Build.cs","$PSScriptRoot\Program.cs","$PSScriptRoot\MainWindow.cs","$PSScriptRoot\Check.cs","$PSScriptRoot\SerialBridge.cs","$PSScriptRoot\Tools.cs","$PSScriptRoot\Flash.cs","$PSScriptRoot\SerialIsp.cs")
& $compiler @opts
if ($LASTEXITCODE -ne 0) {throw 'Desktop compilation failed'}
Write-Output "Built $binary from $source ($hash)"
