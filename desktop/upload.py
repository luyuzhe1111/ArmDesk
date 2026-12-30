"""Only accept packages for an unpublished release of this version."""
import json, hashlib, http.client, os, re, subprocess
from pathlib import Path
repo = os.environ['GITHUB_REPOSITORY']
draft = os.environ['DRAFT_ID']
if not re.fullmatch('[0-9]+',draft):
    raise ValueError('Invalid release ID')
version = json.loads(Path('desktop/package.json').read_text())['version']
def read_draft():
    r = json.loads(subprocess.check_output(['gh','api',f'repos/{repo}/releases/{draft}']))
    if not r['draft'] or r['tag_name'] != 'v'+version:
        raise ValueError('Expected the matching release draft')
    return {a['name']:a for a in r['assets']}
files = sorted(Path('dist').glob('ArmDesk-'+version+'-*'))
if not files:
    raise ValueError('No files found')
for file in files:
    if not re.fullmatch(r'ArmDesk-[\d.]+-(macOS|Linux)-(x64|arm64)\.(dmg|deb|rpm|AppImage)',file.name):
        raise ValueError('Unexpected asset name')
    digest = 'sha256:' + hashlib.sha256(file.read_bytes()).hexdigest()
    previous = read_draft().get(file.name)
    if previous:
        if previous.get('digest') == digest:
            continue
        raise ValueError('An asset with that name already exists')
    url = f'/repos/{repo}/releases/{draft}/assets?name={file.name}'
    conn = http.client.HTTPSConnection('uploads.github.com',timeout=300)
    with file.open('rb') as f:
        conn.request('POST',url,body=f,headers={
            'Authorization':'Bearer '+os.environ['GH_TOKEN'],
            'User-Agent':'ArmDesk-build','Content-Type':'application/octet-stream',
            'Content-Length':str(file.stat().st_size)})
    response = conn.getresponse()
    if response.status != 201 or json.load(response).get('digest') != digest:
        raise RuntimeError(f'Upload or verification failed for {file.name} ({response.status})')
    print(file.name,digest)
    conn.close()
