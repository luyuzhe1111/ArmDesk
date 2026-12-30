"""Build and smoke-test an offline ArmDesk bundle on a native Linux/macOS runner."""
from pathlib import Path
from subprocess import run
import hashlib, json, os, platform, plistlib, shutil, sys, tempfile, time

src = Path(__file__).resolve().parent
version = json.loads((src / 'package.json').read_text())['version']
dest = src.parent / 'dist'
dest.mkdir(exist_ok=True)
cpu = platform.machine()
arch = {'aarch64':'arm64','arm64':'arm64','x86_64':'x64'}[cpu]
osname = sys.platform
electron = '45.8.3'
hashes = {
    'darwin-arm64':'84f1ec67f762bcdefc201c230cbbf289259e9e095ff7327094f6a3c9776a9cb2',
    'darwin-x64':'f95e531c5e2c6ecc4f867b9b8f3e5d636115e4f4cd55b34acc74ff43e6119a5b',
    'linux-arm64':'25f49e194042f771abd72b5524ed4750112d4da7101a3ee35f788c8ddbe1f447',
    'linux-x64':'274b637d90afc70e027efac2423161769b4ccc953c3af248d0287af6e6fe5d4c',
    'tool-x64':'e8c1169c4af66c3184d7ee110713d4be04befe671fa358e2c1591ee840553b03',
    'tool-arm64':'d6a061996de690434996c2a523eafedd0a23780aaf02d69ce364537e71607e94',
}
def call(*args, **kwargs):
    run([str(x) for x in args], check=True, **kwargs)

def fetch(file, url, key):
    call('curl', '--fail', '-sSL', '--retry', '4', '-o', file, url)
    if hashlib.sha256(Path(file).read_bytes()).hexdigest() != hashes[key]:
        raise RuntimeError('Unexpected checksum for ' + key)

def write(file, body):
    file.parent.mkdir(exist_ok=True, parents=True)
    file.write_text(body, encoding='utf8')

def install(resources):
    (resources / 'default_app.asar').unlink(missing_ok=True)
    package = resources / 'app'
    package.mkdir()
    for file in ('package.json', 'main.cjs', 'armdesk.png'):
        shutil.copy(src / file, package)
    for file in ('ArmDesk.html', 'THREE-LICENSE.txt'):
        shutil.copy(src.parent / file, package)

def macos(tmp):
    root = tmp / 'volume'
    root.mkdir()
    call('ditto', '-xk', 'runtime.zip', 'expanded')
    app = root / 'ArmDesk.app'
    Path('expanded/Electron.app').rename(app)
    (root / 'Applications').symlink_to('/Applications')
    contents = app / 'Contents'
    resources = contents / 'Resources'
    install(resources)
    for file in ('LICENSE','LICENSES.chromium.html'):
        if (Path('expanded') / file).is_file():
            shutil.copy(Path('expanded') / file, resources / file)
    icons = tmp / 'ArmDesk.iconset'
    icons.mkdir()
    for n in (16,32,128,256,512):
        for factor in (1,2):
            size = str(n*factor)
            name = f'icon_{n}x{n}' + ('@2x' if factor == 2 else '') + '.png'
            call('sips','-z',size,size,src/'armdesk.png','--out',icons/name)
    call('iconutil','-c','icns',icons,'-o',resources/'ArmDesk.icns')
    plist = contents/'Info.plist'
    info = plistlib.loads(plist.read_bytes())
    (contents / 'MacOS' / info['CFBundleExecutable']).rename(contents / 'MacOS' / 'ArmDesk')
    info.update(CFBundleName='ArmDesk', CFBundleDisplayName='ArmDesk',
                CFBundleExecutable='ArmDesk', CFBundleIconFile='ArmDesk.icns',
                CFBundleIdentifier='io.github.luyuzhe1111.armdesk',
                CFBundleShortVersionString=version, CFBundleVersion=version,
                NSLocalNetworkUsageDescription='连接同一局域网中的 MaixCAM 相机，显示 Wi-Fi 图像。')
    info.pop('CFBundleIconName',None)
    plist.write_bytes(plistlib.dumps(info))
    call('codesign','--force','--deep','--sign','-',app)
    call('codesign','--verify','--deep',app)
    call(contents/'MacOS'/'ArmDesk','--armdesk-smoke',timeout=80)
    dmg = dest / f'ArmDesk-{version}-macOS-{arch}.dmg'
    for i in range(3):
        result = run(['hdiutil','create','-ov','-volname','ArmDesk','-srcfolder',root,'-format','UDZO',dmg])
        if not result.returncode:
            break
        time.sleep(5)
    result.check_returncode()
    call('hdiutil','verify',dmg)

def linux(tmp):
    name = f'ArmDesk-{version}-Linux-{arch}'
    root = tmp / 'payload'
    program = root / 'opt/armdesk'
    program.mkdir(parents=True)
    call('unzip','-q','runtime.zip','-d',program)
    (program / 'electron').rename(program / 'armdesk')
    install(program / 'resources')
    launcher = root / 'usr/bin/armdesk'
    launcher.parent.mkdir(parents=True)
    launcher.symlink_to('/opt/armdesk/armdesk')
    icon = root / 'usr/share/icons/hicolor/512x512/apps/armdesk.png'
    icon.parent.mkdir(parents=True)
    shutil.copy(src / 'armdesk.png', icon)
    desktop = root / 'usr/share/applications/armdesk.desktop'
    write(desktop, """[Desktop Entry]
Type=Application
Name=ArmDesk
Comment=Robot arm and serial console
Exec=armdesk
Icon=armdesk
Terminal=false
Categories=Development;Engineering;
""")
    # Only a temporary, offline test process on a GitHub-hosted runner has this flag.
    # All distribution launchers retain the normal Chromium sandbox.
    flags = ['--armdesk-smoke']
    if os.environ.get('GITHUB_ACTIONS') == 'true':
        flags.append('--no-sandbox')
    call('xvfb-run','-a', program / 'armdesk', *flags, timeout=80)
    image = tmp / 'AppDir'
    shutil.copytree(root, image, symlinks=True)
    (image / 'usr/bin/armdesk').unlink()
    shutil.copy(icon, image / 'armdesk.png')
    shutil.copy(desktop, image / 'armdesk.desktop')
    write(image/'AppRun', '#!/bin/sh\nexec "$APPDIR/opt/armdesk/armdesk" "$@"\n')
    (image/'AppRun').chmod(0o755)
    fetch('tool', f'https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-{cpu}.AppImage', 'tool-'+arch)
    Path('tool').chmod(0o755)
    call('./tool','--appimage-extract-and-run',image,dest / (name+'.AppImage'),
         env=dict(os.environ,ARCH=cpu,VERSION=version))
    spec = tmp / 'armdesk.spec'
    write(spec, f"""Name: armdesk
Version: {version}
Release: 1
Summary: ArmDesk robot arm and serial console
License: LicenseRef-ArmDesk
AutoReqProv: no
Requires: gtk3, nss, alsa-lib, libXtst, libXScrnSaver, libdrm, mesa-libgbm, libXcomposite, libXdamage, libXrandr, libxkbcommon, libxshmfence, libnotify, cups-libs
%global debug_package %{{nil}}
%global __os_install_post %{{nil}}
%description
Offline ArmDesk control, simulation and UART console.
%install
mkdir -p %{{buildroot}}
cp -a "{root}/." %{{buildroot}}/
%files
/opt/armdesk
/usr/bin/armdesk
/usr/share/applications/armdesk.desktop
/usr/share/icons/hicolor/512x512/apps/armdesk.png
%attr(4755,root,root) /opt/armdesk/chrome-sandbox
""")
    call('rpmbuild','--define',f'_topdir {tmp}/rpm','-bb',spec)
    rpm = next((tmp / 'rpm/RPMS').rglob('*.rpm'))
    call('rpm','-K',rpm)
    shutil.copy(rpm,dest / (name+'.rpm'))
    (program / 'chrome-sandbox').chmod(0o4755)
    deb = dest / (name+'.deb')
    write(root / 'DEBIAN/control',f"""Package: armdesk
Version: {version}
Architecture: {'amd64' if arch == 'x64' else 'arm64'}
Section: utils
Priority: optional
Maintainer: ArmDesk <244140283+luyuzhe1111@users.noreply.github.com>
Depends: libgtk-3-0, libnss3, libasound2, libgbm1, libx11-6, libxcomposite1, libxdamage1, libxfixes3, libxrandr2, libxkbcommon0, libdrm2, libxss1, libcups2, libatk-bridge2.0-0, libnotify4
Description: Offline ArmDesk robot arm and UART console
""")
    call('dpkg-deb','--root-owner-group','-Zxz','-z3','--build',root,deb)
    call('dpkg-deb','--info',deb)

with tempfile.TemporaryDirectory(prefix='armdesk-') as directory:
    os.chdir(directory)
    key = osname + '-' + arch
    fetch('runtime.zip',f'https://github.com/electron/electron/releases/download/v{electron}/electron-v{electron}-{key}.zip',key)
    (macos if osname == 'darwin' else linux)(Path(directory))
