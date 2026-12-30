from pathlib import Path
import os,sys,subprocess
here=Path(__file__).resolve().parent
v=here/'.analysis'
subprocess.run([sys.executable,'-m','venv',v],check=True)
p=v/('Scripts/python.exe' if os.name=='nt' else 'bin/python')
subprocess.run([p,'-m','pip','install','-r',here/'requirements.txt'],check=True)
subprocess.run([p,'-m','unittest','-v'],cwd=here,check=True)
