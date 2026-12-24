"""Build a private desktop viewer using the locally installed AdvantageScope 26.0.2.

Only the generated copy in build/ is modified. Keep the upstream license notices
and never ship the extracted application or the user's profile with the simulator.
"""
import hashlib
import json
from pathlib import Path
import shutil
import struct

ROOT = Path(__file__).resolve().parents[1]
APP = Path('/Applications/AdvantageScope.app/Contents/Resources/app.asar')
STOCK = Path.home() / 'Library/Application Support/AdvantageScope'
VIEWER = ROOT / 'build/lit-viewer'
PROFILE = ROOT / 'build/lit-profile'
SHARED = ROOT / 'camera/floodlights.mjs'
RENDERER = ROOT / 'assets/viewer-lights.js'


def replace_once(source, before, after):
    if source.count(before) != 1:
        raise SystemExit('Unsupported AdvantageScope bundle near ' + before[:70])
    return source.replace(before, after, 1)


def renderer(source):
    # Scope the injected symbols to this bundle. Both windows use the same code.
    script = SHARED.read_text().replace('export const ', 'const ') + RENDERER.read_text()
    marker = 'class RobotManager extends ObjectManager {'
    start, rest = source.split(marker)
    rest = replace_once(rest, 'this.mechanismLinesXZ.forEach((entry) => entry.mesh.dispose());',
                        'this.bioBuzzLights?.dispose();\n        this.mechanismLinesXZ.forEach((entry) => entry.mesh.dispose());')
    hook = 'if (object.type === "ghost" && object.color !== this.lastColor)'
    rest = replace_once(rest, hook, 'BioBuzzLights.update(this, object, robotConfig);\n        ' + hook)
    # The ten light components have a translucent fallback for the stock app.
    # Drop those sheets and keep the opaque diffuser bright in shadow.
    hook = 'let sceneMeshes = sceneMeshJSONs.map((json) => loader.parse(json));'
    rest = replace_once(rest, hook, hook + '''
        if (robotConfig.name === "SFR BioBuzz Sim" && object.type === "robot" && index >= 14 && index <= 23) {
            sceneMeshes = sceneMeshes.filter(mesh => {
                if (mesh.material.transparent) {
                    mesh.geometry.dispose();
                    mesh.material.dispose();
                    return false;
                }
                mesh.material.dispose();
                mesh.material = new MeshBasicMaterial({vertexColors:true, side:DoubleSide, toneMapped:false});
                return true;
            });
        }''')
    # Roll off highlights on the aluminum so the overhead lights and close
    # range LEDs can coexist. Apply only to a scene containing this robot.
    hook = 'this.renderer.render(this.scene, this.camera);'
    rest = replace_once(rest, hook, """
        const litRobot = this.objectManagers.some(entry => entry.manager.bioBuzzLights);
        this.renderer.toneMapping = litRobot ? NeutralToneMapping : NoToneMapping;
        this.renderer.toneMappingExposure = litRobot && this.mode === "cinematic" ? .62 : 1;
        """ + hook)
    # One shared Phong finish controls the field, instanced game pieces and
    # robot. Reduce the specular peak and broaden remaining highlights.
    rest = replace_once(rest, 'MATERIAL_SPECULAR = new Color$1(0x666666);',
                        'MATERIAL_SPECULAR = new Color$1(0x1e1e1e);')
    rest = replace_once(rest, 'MATERIAL_SHININESS = 100;', 'MATERIAL_SHININESS = 24;')
    return start + script + '\n' + marker + rest


def desktop(source):
    hook = 'const APP_VERSION = electron.app.isPackaged ? electron.app.getVersion() : "dev";'
    source = replace_once(source, hook, '''
// Separate the viewer's state, caches and assets from the normal installation.
electron.app.setPath("userData", path.resolve(__dirname, "../../lit-profile"));
if (!electron.app.requestSingleInstanceLock()) electron.app.exit(0);
electron.app.on("second-instance", (_, argv) => {
    const hub = hubWindows[0] ?? createHubWindow();
    const connect = () => {
        if (argv.includes("--biobuzz-live")) sendMessage(hub, "start-live", true);
        const file = argv.find(a => a.endsWith(".rlog"));
        if (file) sendMessage(hub, "open-files", {files:[file], merge:false});
    };
    if (hub) {
        if (hub.isMinimized()) hub.restore();
        hub.show();
        if (hub.webContents.isLoading()) hub.webContents.once("dom-ready", connect);
        else connect();
    }
});
''' + hook)
    # A freshly reset desktop profile has a blank Evergreen tab. Only
    # populate that empty placeholder in this viewer. Leave set-up tabs alone.
    hook = '    let applicationState = stateTracker.getSavedApplicationState();'
    source = replace_once(source, hook, hook + """
    const tabs = applicationState?.hubs?.[0]?.state?.tabs;
    if (tabs && !tabs.tabs.some(t => t.type === 3 && t.controller?.sources?.length)) {
        const index = tabs.tabs.findIndex(t => t.type === 3 && t.controller?.game?.startsWith("FRC:")
            && t.controller.sources.length === 0 && !t.renderer);
        if (index !== -1) {
            tabs.tabs[index].controller = jsonfile.readFileSync(path.join(__dirname, "../biobuzz-field.json"));
            tabs.selected = index;
        }
    }
""")
    hook = '    if (firstOpenPath !== null && targetWindow !== null) {'
    source = replace_once(source, hook, """
    if (targetWindow && !firstOpenPath && process.argv.includes("--biobuzz-live")) {
        targetWindow.webContents.once("dom-ready", () => sendMessage(targetWindow, "start-live", true));
    }
""" + hook)
    # Assets already came from this installation. Avoid a second background
    # download of other seasons and the development build's debug windows.
    for block in ['''    startAssetDownloadLoop(() => {
        advantageScopeAssets = loadAssets();
        sendAssets();
    });''', '    startOwletDownloadLoop();', '''        if (firstLoad && !electron.app.isPackaged) {
            window.webContents.openDevTools();
        }''', '        checkForUpdate(false);']:
        source = replace_once(source, block, '')
    return source


def build():
    if not APP.is_file():
        raise SystemExit('This launcher requires AdvantageScope 26.0.2 in /Applications.')
    stamp = VIEWER / '.built'
    key = hashlib.sha256(str(APP.stat().st_mtime_ns).encode())
    for src in (Path(__file__), SHARED, RENDERER, ROOT / 'assets/biobuzz-field.json'):
        key.update(src.read_bytes())
    if stamp.exists() and stamp.read_text() == key.hexdigest():
        return
    with APP.open('rb') as archive:
        _, header, _, length = struct.unpack('<4I', archive.read(16))
        tree = json.loads(archive.read(length))['files']

        def read(relative, node):
            if node.get('unpacked'):
                blob = (APP.with_suffix('.asar.unpacked') / relative).read_bytes()
            else:
                archive.seek(8 + header + int(node['offset']))
                blob = archive.read(node['size'])
            if hashlib.sha256(blob).hexdigest() != node['integrity']['hash']:
                raise SystemExit('Unexpected ASAR content in ' + str(relative))
            return blob

        pkg = json.loads(read('package.json', tree['package.json']))
        if pkg['name'] != 'advantagescope' or pkg['version'] != '26.0.2':
            raise SystemExit('Lighting integration supports AdvantageScope 26.0.2. Found ' + pkg['version'])
        pkg['productName'] = 'BioBuzz Floodlights'
        pkg['name'] = 'biobuzz-floodlights'

        def extract(nodes, parent=Path()):
            for name, node in nodes.items():
                if name in ('.', '..') or '/' in name or 'link' in node:
                    raise SystemExit('Unsupported archive path')
                rel = parent / name
                path = VIEWER / rel
                if 'files' in node:
                    extract(node['files'], rel)
                    continue
                # RLOG uses neither the optional XZ decoder nor the YouTube
                # downloader. Their native binaries can differ after signing.
                if name.endswith('.node') or name.startswith('yt-dlp'):
                    continue
                data = read(rel, node)
                if str(rel) in ('bundles/hub.js', 'bundles/satellite.js'):
                    data = renderer(data.decode()).encode()
                elif str(rel) == 'bundles/main.js':
                    data = desktop(data.decode()).encode()
                elif str(rel) == 'package.json':
                    data = json.dumps(pkg).encode()
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
                if node.get('executable') or node.get('unpacked') and (APP.with_suffix('.asar.unpacked') / rel).stat().st_mode & 0o111:
                    path.chmod(0o755)

        extract(tree)
        shutil.copy2(ROOT / 'assets/biobuzz-field.json', VIEWER / 'biobuzz-field.json')
        for notice in ('LICENSE', 'ThirdPartyLicenses.txt', 'eng.traineddata.gz'):
            shutil.copy2(APP.parent / notice, VIEWER / notice)
        stamp.write_text(key.hexdigest())


def profile():
    PROFILE.mkdir(parents=True, exist_ok=True)
    for original, name in [('state-26_0_2.json', 'state-dev.json'), ('type-memory.json', 'type-memory.json'),
                           ('prefs.json', 'prefs.json')]:
        src, dst = STOCK / original, PROFILE / name
        if src.is_file() and not dst.exists():
            data = json.loads(src.read_text())
            if name == 'prefs.json':
                data.update(userAssetsFolder=None, tbaApiKey='', liveMode='rlog', rlogPort=5800)
            dst.write_text(json.dumps(data))

    def sync(src, dst):
        # Copy changed assets on launch. Never write through symlinks to the stock folders.
        for f in src.rglob('*'):
            if f.is_file():
                target = dst / f.relative_to(src)
                if not target.exists() or target.stat().st_mtime_ns != f.stat().st_mtime_ns:
                    target.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(f, target)

    for name in ('Robot_SFRBioBuzzSim', 'Field3d_SFRBioBuzzSim'):
        src = STOCK / 'userAssets' / name
        if not (src / 'config.json').is_file():
            src = ROOT / 'build/animated' / name
        if not (src / 'config.json').is_file():
            raise SystemExit('Missing ' + name + '. Run assets/build_field.py first.')
        sync(src, PROFILE / 'userAssets' / name)
    for folder in (STOCK / 'autoAssets').glob('*'):
        if '20262027FTC' in folder.name or folder.name.startswith('Joystick_'):
            sync(folder, PROFILE / 'autoAssets' / folder.name)


if __name__ == '__main__':
    build()
    profile()
