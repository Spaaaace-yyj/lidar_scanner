#!/usr/bin/env bash
set -euo pipefail
scanner_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
/usr/bin/python3 - "$scanner_workspace" <<'PYTHON'
from pathlib import Path
import os,sys
workspace=Path(sys.argv[1])
launcher=workspace/'scripts/start_scanner.sh'
def quoted(value):
    value=str(value)
    for char in ['\\','"','`','$']:
        value=value.replace(char,'\\'+char)
    return '"'+value+'"'
applications=Path(os.environ.get('XDG_DATA_HOME',str(Path.home()/'.local/share')))/'applications'
applications.mkdir(parents=True,exist_ok=True)
path=applications/'lidar-scanner.desktop'
path.write_text('[Desktop Entry]\nType=Application\nName=Lidar Scanner\nName[zh_CN]=手持激光扫描仪\n'
                'Comment=Point-LIO 建图与点云项目管理\nExec='+quoted(launcher)+'\n'
                'Icon=applications-engineering\nTerminal=false\nCategories=Science;Graphics;\n',encoding='utf-8')
print('已安装应用菜单入口：'+str(path))
PYTHON
