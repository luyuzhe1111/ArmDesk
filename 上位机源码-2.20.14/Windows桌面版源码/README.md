# ArmDesk Windows 构建说明

此目录是桌面应用源码，运行成品只需要上一级的 ArmDesk.exe。请保留上一级的 ArmDesk.html 作为后续开发的界面源码。编译时将网页内容、桌面串口适配、图标和 WebView2 SDK 组件嵌入 EXE。程序从内部资源载入界面，不会读取旁边改动的网页。

在此目录打开 PowerShell，执行 `.\build.ps1`。默认将上一层的 ArmDesk.html 编译到本目录 dist\ArmDesk.exe。也可传入 -Page 和 -Destination 指定网页与输出目录。Windows 机器需有 64 位 .NET Framework 4.8 自带的 csc.exe。编译不需要 Python 或联网。图标已生成，只有重绘时才需要 icon.py 所列的 Python 包。

SDK 来自 Microsoft.Web.WebView2 1.0.4402.50，构建脚本固定检查 lib 下三个微软 DLL 的 SHA-256，许可文件和声明在 lib 目录。程序在当前用户的本地应用数据目录按内容校验并释放 x64 WebView2 加载组件。网页经 WebView2 内部资源拦截提供，无需本地服务器。串口选择和通信走 Windows System.IO.Ports，网页与硬件协议保持一致。

测试时在单独的临时工作目录中启动成品，传入 --self-test。该模式隔离用户数据，不允许打开串口，会写入 result.txt、测试截图、导出的示例 CSV、工作区 JSON 及隔离的 test-profile。在日志中检查 Workspace JSON true、Workspace confirm true、Workspace undo true、PASS desktop self-test 和 SHUTDOWN OK。内置测试按当前页面结构、默认绕行示例和字段名编写。后续修改功能或默认值时应同步维护 Check.cs。更新前先备份旧版本。若程序正在运行，先保留用户当前会话，另存新构建，关闭后再替换。
## 2.11 扩展

Tools.cs 用只读 COM 获取活动文档的显示网格，并由独立线程读取本地 MJPEG 流。只接受指定的 HTTP 私网 IPv4 /stream，禁止跳转和代理。Flash.cs 负责验证 Intel HEX、查找 OpenOCD 和最终刷写确认。程序不附带 OpenOCD，不通过运动串口发送固件。对设备的写入在 --self-test 模式下禁用。选用当前软件包的 ArmDesk.html 和 Windows 桌面源码一起构建。桌面版的附加功能依赖 WebView2 的私有消息通道。

自测工作目录可选放入 check.hex、fixture.stl 与 stream.txt。分别使用项目原 HEX、示例法兰和本地测试端口。仅在模拟服务器具备先持续推流、第二次连接约 1 秒后断流的行为时传入 stream.txt。对照 Check.cs 的预期条件检查结果。只做基础测试时不放这三个文件即可。

## 2.13 串口助手和双通道下载

原始串口复用现有 System.IO.Ports 桥，打开后由 TerminalDesk 独占、直接按字节读写。自测包括原始端口选择、取消、本机回环与连接释放。测试不打开真实串口。

固件下载使用独立的 SWD 进程或 SerialIsp.cs 的专用下载串口。下载期间 SerialBridge 在本机强制只读，主板协议连接仍然互斥。SerialIsp.cs 对照 AN3155，使用 GET、GET ID、READ MEMORY、EXTENDED ERASE 和 WRITE MEMORY，按 256 字节回读比对，明确勾选才发送 GO。遇到不兼容目标会停止，不尝试解锁或整片擦除。

tests/IspLoopback.cs 可以与 SerialIsp.cs 一起编译成独立的控制台测试程序。测试在内存内模拟设备，不打开硬件。tests/uart.cjs 和 tests/dual-test.cjs 使用 Node.js、playwright-core 和本机 Chrome 模拟串口与原生消息，可从仓库根目录运行。

## 2.14 末端定位

Windows 自测新增 XYZ preview、XYZ boundary、XYZ outside、XYZ restore、XYZ apply 五项，应全部为 true。target.png、target-limit.png 分别记录可达与越界情况。可在工程目录运行 `node tests/target-solver.cjs` 做纯数学测试，`node tests/target-ui.cjs` 和 `node tests/target-edge.cjs` 使用 playwright-core 与本机 Chrome 做离线测试。测试不打开实际端口。
