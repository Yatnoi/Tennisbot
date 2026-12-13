import ast, sys, shutil
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path(sys.argv[1]).expanduser().resolve()/'src/tennisbot_control'
setup=root/'setup.py'; pkg=root/'package.xml'; target=root/'tennisbot_control/capture_controller.py'
s=setup.read_text(); x=pkg.read_text()
if target.exists(): raise SystemExit('Controller already exists; refusing overwrite')
tree=ast.parse(s); calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='setup']; assert len(calls)==1
entries=next(k.value for k in calls[0].keywords if k.arg=='entry_points'); scripts=next(v for k,v in zip(entries.keys,entries.values) if isinstance(k,ast.Constant) and k.value=='console_scripts'); assert isinstance(scripts,ast.List)
pos=sum(map(len,s.splitlines(keepends=True)[:scripts.lineno-1]))+scripts.col_offset+1
s=s[:pos]+"\n            'capture_controller = tennisbot_control.capture_controller:main',"+s[pos:]; ast.parse(s)
r=ET.fromstring(x)
if not any(e.tag in ('depend','exec_depend') and e.text=='std_srvs' for e in r): x=x.replace('</package>','  <exec_depend>std_srvs</exec_depend>\n</package>'); ET.fromstring(x)
for p in (setup,pkg):
    b=p.with_name(p.name+'.before_capture'); assert not b.exists(),b
for p in (setup,pkg): shutil.copy2(p,p.with_name(p.name+'.before_capture'))
setup.write_text(s); pkg.write_text(x); shutil.copy2(Path(__file__).with_name('capture_controller.py'),target)
print('Installed capture_controller; existing motion files unchanged')
