"""Print the EGO catkin dependency closure without building unrelated simulator packages."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def closure(root):
    packages = {}
    for file in Path(root).rglob("package.xml"):
        xml = ET.parse(str(file)).getroot()
        packages[xml.findtext("name")] = xml
    if "ego_planner" not in packages:
        raise ValueError("missing EGO source")
    wanted, todo = set(), ["ego_planner"]
    while todo:
        name = todo.pop()
        if name in wanted or name not in packages:
            continue
        wanted.add(name)
        for field in ("depend", "build_depend", "build_export_depend", "run_depend", "exec_depend"):
            todo.extend(e.text.strip() for e in packages[name].findall(field) if e.text)
    return ";".join(sorted(wanted))


if __name__ == "__main__":
    print(closure(sys.argv[1]))
