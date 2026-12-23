"""Exercise the actual executable, network, recorded pixels, scorer and HTML writer."""
import base64
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

lab = Path(__file__).resolve().parents[1]/'lab.py'
engine = Path(sys.argv[1]).resolve()
with TemporaryDirectory() as directory:
    report = Path(directory)/'two.html'
    cmd = [sys.executable,str(lab),'--engine',str(engine),'--scene','cross','--out',str(report)]
    subprocess.run(cmd, cwd=directory,check=True)
    original = report.read_bytes()
    data = json.loads(original.decode('utf-8').split('id="dataset">',1)[1].split('</script>',1)[0])
    assert len(data['cases'])==1 and data['meta']['fps']==24
    case = data['cases'][0]
    frames = case['frames']
    assert len(frames)==96 and case['id']=='cross'
    assert all(len(f['truth'])==2 for f in frames)
    assert all(base64.b64decode(f['jpg'],validate=True).startswith(b'\xff\xd8') for f in frames)
    assert all(len(f['old']) in (0,4) for f in frames)
    assert any(len(f['modern'])==2 and all(t[4] for t in f['modern']) for f in frames)
    assert any(f['old'] for f in frames) and any(f['fits'] for f in frames)
    for key in ['classic','modern']:
        summary = case['scores'][key]
        assert len(summary['series'])==len(frames)
        assert 0<summary['seen']<=summary['coverage']<=1
        assert 0<=summary['deg']<=45 and 0<=summary['cm']<=30
    assert subprocess.run(cmd,stderr=subprocess.PIPE).returncode!=0
    assert report.read_bytes()==original
    for opts in [('--rpm','91'),('--travel','-1'),('--scene','unknown')]:
        assert subprocess.run(cmd[:-1]+[str(report.parent/'out.html'),*opts],stderr=subprocess.PIPE).returncode
    assert list(report.parent.iterdir())==[report]
    # A no-motion control has exactly repeated images.
    still=subprocess.check_output([str(engine),'travel','0','0'])
    rows=[json.loads(line) for line in still.splitlines()]
    assert len(rows)==96 and len({f['jpg'] for f in rows})==1
    assert all(f['truth']==rows[0]['truth'] for f in rows)
