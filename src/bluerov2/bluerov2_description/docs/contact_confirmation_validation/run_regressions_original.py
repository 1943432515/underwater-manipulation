import os
from pathlib import Path
import subprocess
import sys
root=Path('/home/qx012/underwater_ws/src/bluerov2/bluerov2_description')
env=dict(os.environ)
env['PYTHONPATH']=str(root/'scripts')+os.pathsep+env.get('PYTHONPATH','')
for path in sorted((root/'tests').glob('test_*.py')):
    print(path.name,flush=True)
    subprocess.run([sys.executable,str(path)],env=env,check=True)
