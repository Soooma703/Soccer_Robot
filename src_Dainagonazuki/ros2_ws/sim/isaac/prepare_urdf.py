"""Copy the CAD-exported URDF for Isaac Sim's URDF importer.

The export (Field robot (ver.2026)/export/musashi_description) refers to meshes
as package://musashi_description/..., which the importer cannot resolve on
Windows without a ROS package path. This writes a copy next to this script
with absolute file paths, leaving the export untouched.

usage: python prepare_urdf.py [--rollers | --simple]
"""
import argparse
import pathlib

EXPORT = pathlib.Path(r'C:\Users\somao\Desktop\Study\StudentProject\Field robot（ver.2026）\export\musashi_description')
OUT = pathlib.Path(__file__).resolve().parent / 'assets'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--simple', action='store_true', help='use the model without rollers')
    args = ap.parse_args()
    name = 'musashi_player_cad.urdf' if args.simple else 'musashi_player_cad_rollers.urdf'
    src = EXPORT / 'urdf' / name
    text = src.read_text(encoding='utf-8')
    mesh_root = (EXPORT).as_posix()
    text = text.replace('package://musashi_description', mesh_root)
    OUT.mkdir(parents=True, exist_ok=True)
    dst = OUT / name
    dst.write_text(text, encoding='utf-8')
    print(dst)


if __name__ == '__main__':
    main()
