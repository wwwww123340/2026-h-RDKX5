"""Evaluate each frame independently. No GPIO, drive or camera access."""
import csv
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
from controller import vision_fault


def replay(prefix):
    counts=Counter()
    first={}
    def number(value):
        return float(value) if value else None
    with open(prefix+'.vision.csv',newline='') as source:
        for row in csv.DictReader(source):
            item=SimpleNamespace(x=number(row['x_mm']),stamp=float(row['read_s']),
                                 status=row['status'],source=row['source'],
                                 velocity=number(row['velocity_mm_s']))
            reason=vision_fault(item,float(row['done_s'])) or 'ok'
            counts[reason]+=1
            first.setdefault(reason,int(row['seq']))
    return dict(counts),first


if __name__=='__main__':
    for name in ('level_capture','hybrid_roll_v2'):
        counts,first=replay(str(Path(__file__).with_name(name)))
        print(name,counts,'first frame per status',first)
