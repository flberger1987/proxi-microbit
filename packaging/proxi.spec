# PyInstaller build. Run from the repository root after tools/native.py.
from pathlib import Path
import sys
from PyInstaller.utils.hooks import collect_submodules
root = Path(SPECPATH).parent
native = root / 'build/desktop/native'
mac = sys.platform == 'darwin'
platform_modules = ['winrt'] if sys.platform == 'win32' else []
hidden = collect_submodules('bleak') + [n for pkg in platform_modules for n in collect_submodules(pkg)]
helpers = [(str(p),'native') for p in native.iterdir() if p.name=='virtual-proxi' or p.suffix in ('.dll','.dylib','.so','.exe')]
assert len(helpers)==5, helpers
datas = [(str(root/'tools/assets'),'assets'),(str(root/'tools/telemetry_gui/locales'),'telemetry_gui/locales'),
         (str(root/'binaries'/'proxi-initial.hex'),'binaries'),(str(root/'binaries'/'manifest.json'),'binaries'),
         (str(root/'LICENSE'),'.'),(str(root/'LICENSES'),'LICENSES')]
datas.append((str(root/"build/desktop/notices"),"LICENSES/packages"))
a = Analysis([str(root/'tools/desktop.py')],pathex=[str(root/'tools')], binaries=helpers,
             datas=datas, hiddenimports=hidden,
             excludes=['ziglang','pytest','IPython','notebook','tkinter','PyQt5','PySide6','PySide2'],
             hooksconfig={'matplotlib':{'backends':['QtAgg','Agg']}})
pyz=PYZ(a.pure)
exe=EXE(pyz,a.scripts,[],exclude_binaries=True,name='Proxi',console=False,upx=False,
        disable_windowed_traceback=False,argv_emulation=False)
coll=COLLECT(exe,a.binaries,a.datas,strip=False,upx=False,name='Proxi')
if mac:
    app=BUNDLE(coll,name='Proxi.app',bundle_identifier='org.proximicro.dashboard',
        info_plist={'NSBluetoothAlwaysUsageDescription':'Connect to your Proxi for live telemetry and setup.',
                    'NSBluetoothPeripheralUsageDescription':'Connect to Proxi for telemetry.',
                    'NSHighResolutionCapable':True,'CFBundleShortVersionString':'1.0.0','CFBundleVersion':'57'})
