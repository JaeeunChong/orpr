"""Refresh the portable copy of the viewer."""
from pathlib import Path
import shutil
HERE=Path(__file__).resolve().parent
if __name__=='__main__':
    shutil.copyfile(HERE/'viewer.html',HERE/'HY-RIDER_Viewer.html')
