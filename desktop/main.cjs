'use strict';
const {app, BrowserWindow, dialog} = require('electron');
const path = require('node:path');
const {pathToFileURL} = require('node:url');
const page = path.join(__dirname, 'ArmDesk.html');
const local = pathToFileURL(page).href;
const smoke = process.argv.includes('--armdesk-smoke');
let win;
app.enableSandbox();
app.setName('ArmDesk');
if (smoke) {
  const fs = require('node:fs');
  app.setPath('userData', fs.mkdtempSync(path.join(app.getPath('temp'), 'armdesk-test-')));
  setTimeout(() => app.exit(3), 45000).unref();
}
function allowSerial(wc, permission) {
  return !smoke && permission === 'serial' && win && !win.isDestroyed()
    && wc === win.webContents && wc.getURL().split('#')[0] === local;
}
async function choose(event, ports, wc, callback) {
  event.preventDefault();
  let choice = '';
  try {
    if (!allowSerial(wc, 'serial')) return;
    if (!ports.length) {
      await dialog.showMessageBox(win, {message:'未找到串口', detail:'请检查接线、驱动和系统串口访问权限。'});
      return;
    }
    for (let offset = 0; offset < ports.length; offset += 5) {
      const list = ports.slice(offset, offset + 5);
      const buttons = ['取消', ...list.map(p => p.portName || p.displayName || p.portId)];
      if (ports.length > offset + 5) buttons.push('下一页');
      const {response} = await dialog.showMessageBox(win, {
        message:'选择串口', detail:'请核对设备名称和端口，确认后打开。', buttons,
        cancelId:0, defaultId:0, noLink:true
      });
      if (response <= 0) break;
      if (response <= list.length) {
        if (allowSerial(wc, 'serial')) choice = list[response - 1].portId;
        break;
      }
    }
  } catch (e) { console.error(e.message); }
  finally { callback(choice); }
}
async function start() {
  win = new BrowserWindow({title:'ArmDesk', width:1440, height:920, minWidth:850,
    minHeight:600, show:false, backgroundColor:'#f5f6fa', icon:path.join(__dirname, 'armdesk.png'),
    webPreferences:{nodeIntegration:false, contextIsolation:true, sandbox:true, webSecurity:true}});
  const wc = win.webContents;
  win.setMenuBarVisibility(false);
  wc.setWindowOpenHandler(() => ({action:'deny'}));
  wc.on('will-navigate', e => e.preventDefault());
  wc.on('will-attach-webview', e => e.preventDefault());
  wc.session.setPermissionCheckHandler((webContents, permission) => !!allowSerial(webContents, permission));
  wc.session.setPermissionRequestHandler((webContents, permission, reply) => reply(!!allowSerial(webContents, permission)));
  wc.session.on('select-serial-port', choose);
  let leaving = false;
  win.on('close', event => {
    if (leaving || wc.isDestroyed()) return;
    event.preventDefault();
    leaving = true;
    Promise.race([
      wc.executeJavaScript("(async()=>{await window.TerminalDesk?.close();if(typeof leave==='function')leave();if(typeof port!=='undefined'&&port)await disconnect('正在关闭程序')})()"),
      new Promise(resolve => setTimeout(resolve, 1800))
    ]).catch(()=>{}).finally(()=>{ if (!win.isDestroyed()) win.destroy(); });
  });
  await win.loadFile(page);
  if (!smoke) { win.show(); return; }
  const ok = await wc.executeJavaScript("(()=>{const el=k=>document.getElementById(k);"+
    "if(!navigator.serial||typeof require!=='undefined'||!window.MaixView||!window.FwDesk)return false;"+
    "el('nav12').click();el('utLoop').click();el('utDraft').value='ArmDesk';"+
    "el('utDraft').dispatchEvent(new Event('input'));el('utSend').click();el('utHex').click();"+
    "const good=el('utTx').textContent==='7'&&el('utRx').textContent==='7'&&el('utRows').children.length===2;"+
    "el('utLoop').click();return good&&!TerminalDesk.busy()})()");
  console.log('ArmDesk offline UART loopback:', ok);
  app.exit(ok ? 0 : 1);
}
app.on('window-all-closed', () => app.quit());
app.whenReady().then(start).catch(e => { console.error(e); app.exit(2); });
