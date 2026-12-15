#!/usr/bin/env python3
"""Review saved map geometry. Does not publish motion or clearance permission."""
import argparse
import json
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from tunnel_geometry import detect
from tunnel_space import annotate_spaces
from audit_truth_3d_map import read_map

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    points=read_map(args.pcd)
    candidates=annotate_spaces(detect(points),points)
    result=dict(source=str(args.pcd.resolve()),scope='Offline saved-map review; no live obstacle or free-space evidence',
                candidates=candidates,passage_clear=False,unfold_clear=False)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
