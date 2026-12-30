# Linux 与 macOS 构建

desktop/build.py 按本机架构构建 Linux x64、Linux ARM64、Intel Mac 或 Apple 芯片 Mac。用 Python 3 运行，构建过程联网下载固定版本的 Electron 和 Linux AppImage 工具，并核对包摘要。应用界面与三维引擎在本地，使用时无需启动开发服务器。运行环境和三维界面分别保留 Electron、Chromium 和 Three.js 许可文件。

1. 在目录 desktop/package.json 更新版本号，核对 ArmDesk.html 版本与 Windows 构建。安装依赖见 .github/workflows/desktop-release.yml。
2. 在仓库根目录执行 python3 desktop/build.py。Linux 需要打包工具、Xvfb 和桌面运行库。macOS 需要系统自带的镜像、图标和签名工具。脚本输出 dist 文件夹。
3. 发布时先创建与版本号一致的 GitHub Release 草稿，例如 v2.13.0。对 main 手动启动 Build ArmDesk desktop packages，输入草稿的数字 ID。四个任务会分别启动离线应用、检查 Web Serial 和回环收发，再把包上传到同版本草稿。上传脚本校验 SHA-256，不覆盖同名但内容不同的文件，不自动公开发布。
4. 确认 Windows 版、资料包和校验清单也已就绪后再发布。macOS 为本地签名，未做 Apple 开发者签名和公证。Linux AppImage 需要系统支持沙箱和 FUSE。真机图形加速、桌面权限和串口驱动需单独核对。

Windows 原生烧录、活动 SOLIDWORKS 读取和图传定格依赖 Windows 桥。Linux 与 macOS 使用网页功能和 Electron 系统串口选择器。程序只允许本地界面请求串口访问。
