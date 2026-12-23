"""Generate one self-contained offline report, using only Python's standard library."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from tracks import single_panel, tracks
from score import score

HERE = Path(__file__).resolve().parent
CASES = dict(travel='旋转平移', spin='原地旋转', reverse='突然换向', cover='交替遮挡',
             cross='双车交会', light='暗光拖影')
FPS = 24


def simulate(binary, name, rpm, travel):
    cmd = [str(binary.resolve()), name, str(rpm), str(travel)]
    result = subprocess.run(cmd, stdout=subprocess.PIPE, check=True)
    frames = [json.loads(line) for line in result.stdout.splitlines()]
    if len(frames) != 96:
        raise ValueError(f'Incomplete {name} stream')
    return frames


def analyse(frames, name, rpm):
    # The tracking API only accepts measurement lists. Reference data first
    # enters after both sets of trajectories are complete.
    old = tracks([single_panel(f['old']) for f in frames], refine=False)
    new = tracks([[p[:3] for p in f['fits']] for f in frames], refine=True)
    for f, classic, modern in zip(frames, old, new):
        f.update(classic=classic, modern=modern)
    reversal = 48 if name == 'reverse' and rpm else None
    return {key: score(frames, key, reversal, FPS) for key in ('classic', 'modern')}


def dump(data):
    return json.dumps(data, ensure_ascii=False, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')


def write(args, handle):
    def asset(filename):
        return (HERE/'web'/filename).read_text(encoding='utf-8')
    handle.write(asset('index.html').replace('/* STYLES */', asset('style.css')))
    handle.write('<script type="application/json" id="dataset">')
    meta = {'rpm':args.rpm, 'travel':args.travel, 'fps':FPS, 'schema':1}
    handle.write('{"meta":' + dump(meta) + ',"cases":[')
    for i, name in enumerate(CASES if args.scene=='all' else [args.scene]):
        frames = simulate(args.engine, name, args.rpm, args.travel)
        scores = analyse(frames, name, args.rpm)
        print(name, dump({k: {p:round(v,3) if isinstance(v,float) else v
                             for p,v in s.items() if p!='series'} for k,s in scores.items()}), flush=True)
        if i:
            handle.write(',')
        handle.write(dump({'id':name, 'name':CASES[name], 'frames':frames, 'scores':scores}))
    handle.write(']}</script><script>\n'+asset('viewer.js')+'\n</script></body></html>\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine',type=Path,default=HERE.parent/'build-twin'/'roboBase4')
    parser.add_argument('--scene',choices=['all',*CASES],default='all')
    parser.add_argument('--rpm',type=int,default=27,help='rotation magnitude in rpm, 0..90')
    parser.add_argument('--travel',type=int,default=104,help='total horizontal travel in cm, 0..108')
    parser.add_argument('--out',type=Path,default=Path('roboBase4.html'))
    args = parser.parse_args()
    if not (0<=args.rpm<=90 and 0<=args.travel<=108):
        parser.error('Expected --rpm 0..90 and --travel 0..108')
    if args.out.suffix.lower() != '.html' or not args.out.parent.is_dir():
        parser.error('Use a new .html file in an existing directory')
    if not args.engine.is_file():
        parser.error('Build the C++ engine first or supply --engine')
    try:
        handle = args.out.open('x', encoding='utf-8')
    except FileExistsError:
        parser.error('Output already exists. Select a fresh --out path.')
    try:
        with handle:
            write(args,handle)
    except BaseException:
        args.out.unlink(missing_ok=True)
        raise
    print('Open', args.out.resolve())


if __name__ == '__main__':
    try:
        main()
    except (OSError, subprocess.CalledProcessError, ValueError) as exc:
        sys.exit(str(exc))
