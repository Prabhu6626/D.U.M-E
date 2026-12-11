import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

def config(package,name):
    return json.loads((Path(get_package_share_directory(package))/'config'/name).read_text())

def nanos(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec
