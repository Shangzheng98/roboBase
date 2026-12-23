"""End-to-end checks for the real legacy code, ONNX weights, and offline report."""
import base64
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

APP = Path(sys.argv.pop(1)).resolve()
STUDIO = Path(__file__).resolve().parents[1]


class Comparison(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.workdir = Path(self.temp.name)

    def run_app(self, *options, success=True):
        result = subprocess.run([str(APP), *map(str, options)], cwd=self.workdir,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=35)
        self.assertEqual(result.returncode, 0 if success else 1, result.stderr)
        return result

    def report(self, name, *options):
        path = self.workdir / (name + '.html')
        self.run_app('--out', path, *options)
        html = path.read_text(encoding='utf-8')
        payload = html.split('<script type="application/json" id="clip">', 1)[1].split('</script>', 1)[0]
        self.assertNotIn('<', payload)
        self.assertNotIn('src="http', html)
        clip = json.loads(payload)
        for frame in clip['frames']:
            self.assertIn(len(frame['points']), (0, 4))
            self.assertEqual(len(frame['ms']), 2)
            self.assertTrue(all(t >= 0 for t in frame['ms']))
            for x, y, w, h, score in frame['ai']:
                self.assertTrue(0 <= x < x+w <= clip['width'])
                self.assertTrue(0 <= y < y+h <= clip['height'])
                self.assertTrue(0 < score <= 1)
            self.assertTrue(base64.b64decode(frame['jpg'], validate=True).startswith(b'\xff\xd8'))
        return clip

    def test_legacy_and_onnx(self):
        clip = self.report('demo')
        frames = clip['frames']
        self.assertTrue(clip['demo'] and clip['builtin'] and clip['red'])
        self.assertEqual((clip['fps'], clip['width'], clip['height'], len(frames)), (24,640,480,144))
        self.assertFalse(clip['truncated'])
        self.assertEqual(frames[0]['roi'], [0,0,640,480])
        self.assertTrue(frames[0]['points'] and frames[0]['ai'])
        self.assertLess(frames[1]['roi'][2], 640)
        self.assertTrue(any(f['ai'] and not f['points'] for f in frames[48:96]))
        self.assertTrue(any(not f['ai'] and not f['points'] for f in frames[96:]))
        self.assertGreater(len({f['jpg'] for f in frames}), 100)
        blue = self.report('blue', '--color', 'blue', '--frames', 4)
        self.assertTrue(blue['truncated'] and not blue['red'])
        self.assertEqual(len(blue['frames']), 4)
        self.assertTrue(blue['frames'][0]['ai'])
        part = self.report('part', '--start', 75, '--frames', 1)
        self.assertEqual(part['start'], 75)
        self.assertEqual(part['frames'][0]['jpg'], frames[75]['jpg'])
        self.assertEqual(part['frames'][0]['roi'], frames[75]['roi'])
        self.assertEqual(part['frames'][0]['points'], frames[75]['points'])

    @unittest.skipUnless(shutil.which('ffmpeg'), 'ffmpeg not installed')
    def test_real_video_file(self):
        # Use a clip with varying colors and an awkward filename, no live camera.
        source = self.workdir / '录像 & <frames>.mp4'
        subprocess.run(['ffmpeg', '-v', 'error', '-f', 'lavfi', '-i',
                        'testsrc2=size=320x180:rate=12:duration=1',
                        '-vcodec', 'mpeg4', str(source)], check=True, timeout=10)
        clip = self.report('full', '--input', source)
        self.assertFalse(clip['demo'] or clip['truncated'])
        self.assertEqual(clip['title'], source.name)
        self.assertEqual((clip['width'], clip['height'], clip['fps']), (320,180,12))
        self.assertEqual(len(clip['frames']), 12)
        part = self.report('slice', '--input', source, '--start', 5, '--frames', 3)
        self.assertTrue(part['truncated'])
        self.assertEqual([f['jpg'] for f in part['frames']],
                         [f['jpg'] for f in clip['frames'][5:8]])
        self.run_app('--input', source, '--start', 12, success=False)

    def test_error_paths(self):
        for bad in (['--input', 'missing.mp4'], ['--color', 'green'], ['--frames', 0],
                    ['--frames', 601], ['--start', 145], ['--confidence', 0.1],
                    ['--yolo', 'missing.onnx'], ['--out', 'clip.mp4'], ['--out']):
            self.run_app(*bad, success=False)
        self.assertFalse(list(self.workdir.iterdir()))
        existing = self.workdir / 'roboBase3.html'
        existing.write_text('keep me')
        self.run_app(success=False)
        self.assertEqual(existing.read_text(), 'keep me')

    def test_external_model(self):
        try:
            import onnx  # noqa: F401
        except ImportError:
            self.skipTest('optional ONNX fixture generator requires onnx')
        for kind in ('boxes','keypoints','invalid','raw','shape'):
            model = self.workdir / (kind + '.onnx')
            subprocess.run([sys.executable, str(STUDIO / 'import/make_fixture.py'), str(model),
                            '--kind', kind], check=True, timeout=10)
            args = ['--yolo', model, '--size', 64, '--class', 1, '--frames', 1]
            if kind in ('boxes','keypoints'):
                clip = self.report(kind, *args)
                self.assertFalse(clip['builtin'])
                self.assertEqual(clip['yolo'], {'size':64, 'classId':1, 'confidence':0.5})
                self.assertEqual([box[:4] for box in clip['frames'][0]['ai']], [[80,120,480,240]])
            else:
                self.run_app(*args, success=False)


if __name__ == '__main__':
    unittest.main(verbosity=2)
