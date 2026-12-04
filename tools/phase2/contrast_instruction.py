"""Keep the observer, map and options fixed; change only which landmark the user names."""
import json
from pathlib import Path
import argparse

from rank_views import run

TABLE="Find the cardboard carton beside the table, not the carton near the tall shelving unit."


def main():
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    root=p.parse_args().root
    rows=[]
    for name,shelf_side in (("a",1),("b",-1),("holdout",-1)):
        folder=root/("set-"+name)/"start"
        original=json.loads((folder/"rank-map-19.json").read_text())
        record=run(folder,"map",folder/"contrast-table-map.json",TABLE,19)
        options={c["id"]:c for c in json.loads((folder/"choices.json").read_text())}
        site=record.get("parsed",{}).get("site")
        rows.append(dict(layout=name,shelf_site=original.get("parsed",{}).get("site"),table_site=site,
                         table_side_correct=site in options and shelf_side*options[site]["bearing"]<0,
                         false_visible=record.get("parsed",{}).get("visible_target")))
    (root/"contrast.json").write_text(json.dumps(rows,indent=2))
    print(rows)


if __name__=="__main__":
    main()