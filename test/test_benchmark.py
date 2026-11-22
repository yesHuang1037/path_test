#!/usr/bin/env python3
"""End-to-end checks using small synthetic maps; no display or GUI calls."""
import argparse
import copy
import importlib.util
import json
import math
import os
import signal
import shutil
import struct
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
import zlib
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
args = argparse.ArgumentParser()
args.add_argument('--executable', type=Path, default=ROOT / 'build/play')
OPTIONS, REMAINING = args.parse_known_args()
sys.argv = [sys.argv[0]] + REMAINING
spec = importlib.util.spec_from_file_location('benchmark_script', ROOT / 'scripts/run_benchmark.py')
MODULE = importlib.util.module_from_spec(spec)
spec.loader.exec_module(MODULE)


def load(path):
    return json.loads(path.read_text())


def report_table(directory, header, section=None):
    content = (directory / 'summary.md').read_text()
    if section:
        content = content.split('## '+section+'\n', 1)[1].split('\n## ', 1)[0]
    lines = iter(content.splitlines())
    for line in lines:
        if line == '| ' + ' | '.join(header) + ' |':
            next(lines)
            rows = []
            for line in lines:
                if not line.startswith('|'):
                    break
                rows.append(dict(zip(header, (value.strip() for value in line.strip('|').split('|')))))
            return rows
    raise AssertionError(f'Missing report table: {header}')


def png_pixels(path):
    data = path.read_bytes()
    if data[:8] != b'\x89PNG\r\n\x1a\n':
        raise AssertionError('Invalid PNG signature')
    compressed, position = bytearray(), 8
    while position < len(data):
        length = struct.unpack_from('>I', data, position)[0]
        kind, content = data[position+4:position+8], data[position+8:position+8+length]
        if kind == b'IHDR':
            width, height, depth, color, _, _, interlace = struct.unpack('>IIBBBBB', content)
            if (depth, color, interlace) != (8, 2, 0):
                raise AssertionError('Expected non-interlaced RGB8 PNG')
        elif kind == b'IDAT':
            compressed.extend(content)
        position += length+12
    raw, stride = zlib.decompress(compressed), width*3
    previous = bytearray(stride)
    pixels = []
    for row_number in range(height):
        offset = row_number*(stride+1)
        filtering = raw[offset]
        current = bytearray(raw[offset+1:offset+1+stride])
        for column in range(stride):
            left = current[column-3] if column >= 3 else 0
            above = previous[column]
            upper_left = previous[column-3] if column >= 3 else 0
            prediction = left+above-upper_left
            distances = [abs(prediction-value) for value in (left, above, upper_left)]
            paeth = (left, above, upper_left)[distances.index(min(distances))]
            current[column] = (current[column]+(0, left, above, (left+above)//2, paeth)[filtering]) & 255
        pixels.extend(tuple(current[column:column+3]) for column in range(0, stride, 3))
        previous = current
    return width, height, pixels


class BenchmarkTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='tdt-benchmark-')
        self.root = Path(self.temp.name)
        self.environment = dict(os.environ, DISPLAY='', QT_QPA_PLATFORM='offscreen', PYTHONDONTWRITEBYTECODE='1')

    def tearDown(self):
        self.temp.cleanup()

    def image(self, name='map.pgm', width=60, height=40, wall=False, occupied=False):
        data = bytearray([0 if occupied else 255] * (width*height))
        if wall:
            for y in range(height):
                data[y*width+width//2] = 0
        path = self.root / name
        path.write_bytes(f'P5\n{width} {height}\n255\n'.encode() + data)
        return path

    def run_script(self, output, *options, expected=0):
        command = [sys.executable, '-B', str(ROOT / 'scripts/run_benchmark.py'),
                   '--executable', str(OPTIONS.executable.resolve()), '--output-dir', str(output)] + list(map(str, options))
        result = subprocess.run(command, cwd='/tmp', env=self.environment, capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, expected, result.stdout + result.stderr)
        return result

    def direct(self, *options):
        return subprocess.run([str(OPTIONS.executable.resolve())] + list(map(str, options)),
                              cwd='/tmp', env=self.environment, capture_output=True, text=True, timeout=60)

    def assert_compact(self, directory):
        manifest = load(directory / 'manifest.json')
        expected = {'summary.md', 'results.csv', 'records.jsonl', 'inputs.json', 'manifest.json', 'map.png'}
        if manifest['slow_images']:
            expected.add('slowest')
        self.assertEqual({path.name for path in directory.iterdir()}, expected)
        self.assertEqual(manifest['format_version'], 2)
        self.assertEqual(manifest['timing_version'], 2)
        self.assertEqual(load(directory / 'inputs.json')['timing_version'], 2)
        self.assertEqual(manifest['image_selection_version'], 2)
        self.assertEqual(manifest['completion']['completed'], len(MODULE.read_rows(directory)))
        for removed in ('execution_wall_seconds', 'report_wall_seconds', 'wall_seconds'):
            self.assertNotIn(removed, manifest)
        self.assert_slow_images(directory)

    def assert_slow_images(self, directory):
        manifest = load(directory / 'manifest.json')
        rows, records = MODULE.read_rows(directory), MODULE.read_records(directory)
        expected = []
        for passed, group in ((True, 'success'), (False, 'failure')):
            candidates = []
            for row in rows:
                record = records[int(row['case_id'])]
                if row['passed'] == str(int(passed)) and any(len(record[field]) >= 2 for field in ('front', 'path')):
                    candidates.append(row)
            candidates.sort(key=lambda row: (-float(row['total_ms']), int(row['case_id'])))
            candidates = candidates[:manifest['slow_image_count']]
            expected += [dict(rank=rank, case_id=int(row['case_id']), passed=passed,
                             total_ms=float(row['total_ms']), path=f"slowest/{group}/case_{row['case_id']}.png")
                         for rank, row in enumerate(candidates, 1)]
        self.assertEqual(manifest['slow_images'], expected)
        self.assertEqual({path.relative_to(directory).as_posix() for path in (directory / 'slowest').rglob('*.png')},
                         {image['path'] for image in expected})
        report = (directory / 'summary.md').read_text()
        for image in manifest['slow_images']:
            self.assertIn(f"]({image['path']})", report)

    def timing_rows(self, directory, passed=True):
        return report_table(directory, ['阶段', '次数', '累计 ms', '平均 ms', 'P95 ms', '最大 ms'],
                            ('成功' if passed else '失败')+'样例阶段耗时')

    def assert_timing_statistics(self, directory):
        rows = MODULE.read_rows(directory)
        for passed in (True, False):
            selected = [row for row in rows if row['passed'] == str(int(passed))]
            statistics = self.timing_rows(directory, passed)
            self.assertEqual(len(statistics), 7)
            for stage, actual in zip(MODULE.STAGES, statistics):
                values = sorted(float(row[stage]) for row in selected if row[stage])
                self.assertEqual(actual['阶段'], MODULE.STAGE_NAMES[stage])
                self.assertEqual(actual['次数'], str(len(values)))
                if values:
                    expected = (sum(values), sum(values)/len(values), values[math.ceil(.95*len(values))-1], values[-1])
                    for column, value in zip(('累计 ms', '平均 ms', 'P95 ms', '最大 ms'), expected):
                        self.assertEqual(actual[column], f'{value:.3f}')
                else:
                    self.assertTrue(all(actual[column] == '—' for column in ('累计 ms', '平均 ms', 'P95 ms', '最大 ms')))
        records = MODULE.read_records(directory)
        for row in rows:
            self.assertEqual(records[int(row['case_id'])]['total_ms'], float(row['total_ms']))
            self.assertGreaterEqual(float(row['total_ms']), sum(float(row[stage]) for stage in MODULE.STAGES[1:-1] if row[stage]))

    def assert_replay(self, directory, case_id):
        cv2, numpy = mock.MagicMock(), mock.MagicMock()
        image = mock.Mock(shape=(40, 60, 3))
        cv2.imread.return_value = image
        cv2.cvtColor.return_value = image
        cv2.waitKey.return_value = ord('q')
        numpy.array.side_effect = lambda points, dtype: points
        with mock.patch.dict(sys.modules, cv2=cv2, numpy=numpy), mock.patch.object(MODULE.subprocess, 'Popen') as process:
            self.assertEqual(MODULE.main(['--replay', str(directory), '--case-id', str(case_id)]), 0)
        process.assert_not_called()
        cv2.imshow.assert_called_once()
        record = MODULE.read_records(directory, {case_id})[case_id]
        resolution = load(directory / 'inputs.json')['resolution']
        expected = [(round(point['x']/resolution), round(point['y']/resolution)) for point in record['path']]
        self.assertTrue(any(call.args[1] == [expected] for call in cv2.polylines.call_args_list))

    def test_seed_map_report_and_historical_rerun(self):
        image = self.image()
        original, duplicate, rerun = [self.root / x for x in ('original', 'duplicate', 'rerun')]
        result = self.run_script(original, '--map', image, '--resolution', '.1', '--count', 8, '--seed', 314159)
        self.run_script(duplicate, '--suite', 'random', '--map', image, '--resolution', '.1', '--count', 8, '--seed', 314159)
        inputs = load(original / 'inputs.json')
        self.assertEqual(inputs['cases'], load(duplicate / 'inputs.json')['cases'])
        self.assertEqual(len(inputs['cases']), 8)
        for case in inputs['cases']:
            self.assertTrue(0 <= case['start_x'] < 6)
            self.assertTrue(0 <= case['start_y'] < 4)
            self.assertNotEqual((case['start_x'], case['start_y']), (case['end_x'], case['end_y']))
        rows = MODULE.read_rows(original)
        self.assertEqual(len(rows), 8)
        self.assertEqual(sum(row['passed'] == '1' for row in rows), 8)
        for row in rows:
            self.assertGreater(float(row['total_ms']), 0)
            self.assertGreaterEqual(float(row['total_ms']), sum(float(row[s]) for s in MODULE.STAGES[1:-1] if row[s]))
        self.assertIn('total_ms=', result.stdout)
        summary = report_table(original, ['计划数量', '完成数量', '成功数', '失败数', '成功率'])
        self.assertEqual(summary, [{'计划数量': '8', '完成数量': '8', '成功数': '8', '失败数': '0', '成功率': '100.00%'}])
        timing = next(row for row in self.timing_rows(original) if row['阶段']=='单例总耗时')
        self.assertAlmostEqual(float(timing['累计 ms']), sum(float(row['total_ms']) for row in rows), places=3)
        self.assertEqual(len(self.timing_rows(original)), 7)
        self.assert_timing_statistics(original)
        self.assertIn('单例总耗时已扣除初始化耗时', (original / 'summary.md').read_text())
        report = (original / 'summary.md').read_text()
        for removed in ('测试组', '| 结果 |', 'ordinary_all', '前后端统计', 'passed', 'failed', 'OSQPCorridor'):
            self.assertNotIn(removed, report)
        self.run_script(rerun, '--rerun', original, '--case-id', 3, '--headless')
        self.assertEqual(load(rerun / 'inputs.json')['cases'], inputs['cases'])
        self.assertEqual([r['case_id'] for r in MODULE.read_rows(rerun)], ['3'])
        self.assertEqual(load(rerun / 'manifest.json')['seed'], 314159)
        a, b = MODULE.read_records(original)[3], MODULE.read_records(rerun)[3]
        for field in ('front', 'path', 'corridors', 'motion'):
            self.assertEqual(a[field], b[field])
        self.assertEqual(a['reason'], b['reason'])
        self.assert_compact(original)
        self.assert_compact(rerun)
        self.assertEqual(report_table(rerun, ['计划数量', '完成数量', '成功数', '失败数', '成功率'])[0]['计划数量'], '1')
        self.assertEqual(len((original / 'records.jsonl').read_text().splitlines()), 8)
        self.assert_replay(original, 3)
        snapshot = Path(load(rerun / 'manifest.json')['command'][load(rerun / 'manifest.json')['command'].index('--inputs')+1])
        self.assertFalse(snapshot.exists())
        image.unlink()
        restored = self.root / 'restored'
        self.run_script(restored, '--rerun', original, '--case-id', 3, '--headless')
        self.assert_replay(restored, 3)
        # Historical snapshot checksum is enforced before executing a rerun.
        (original / 'map.png').write_bytes(b'corrupted')
        self.run_script(self.root / 'corrupt', '--rerun', original, '--headless', expected=2)

    def test_unreachable_cases_count_as_failure_and_skip_backend(self):
        output = self.root / 'wall'
        self.run_script(output, '--map', self.image(wall=True), '--count', 20, '--seed', 42)
        rows = MODULE.read_rows(output)
        failures = [r for r in rows if r['reason']=='frontend_failure']
        self.assertTrue(failures)
        for row in failures:
            self.assertEqual(row['backend_attempted'], '0')
            self.assertEqual(row['optimize_ms'], '')
            self.assertGreater(float(row['total_ms']), 0)
        records = self.timing_rows(output, False)
        search = next(row for row in records if row['阶段']=='路径搜索')
        optimize = next(row for row in records if row['阶段']=='轨迹优化')
        self.assertEqual(int(search['次数']), len(failures))
        self.assertEqual(int(optimize['次数']), 0)
        values = sorted(float(row['search_ms']) for row in failures)
        for column, expected in [('累计 ms', sum(values)), ('平均 ms', sum(values)/len(values)), ('P95 ms', values[math.ceil(.95*len(values))-1]), ('最大 ms', values[-1])]:
            self.assertAlmostEqual(float(search[column]), expected, places=3)
        self.assert_timing_statistics(output)
        reasons = report_table(output, ['原因', '数量'])
        self.assertEqual(next(row['数量'] for row in reasons if row['原因']=='前端未找到路径'), str(len(failures)))
        self.assertEqual(sum(int(row['数量']) for row in reasons), sum(row['passed']=='0' for row in rows))
        rerun = self.root / 'failures'
        self.run_script(rerun, '--rerun', output, '--headless', '--failed-only')
        self.assertEqual(len(MODULE.read_rows(rerun)), len([r for r in rows if r['passed']=='0']))
        self.assert_compact(output)
        self.assert_compact(rerun)

    def test_legacy_summary_rerun_and_replay(self):
        original, legacy = self.root / 'original', self.root / 'legacy'
        self.run_script(original, '--map', self.image(), '--count', 3, '--seed', 42)
        records = MODULE.read_records(original)
        shutil.copytree(original, legacy)
        (legacy / 'records.jsonl').unlink()
        (legacy / 'cases').mkdir()
        for case_id, record in records.items():
            MODULE.write_json(legacy / 'cases' / f'{case_id}.json', record)
        manifest = load(legacy / 'manifest.json')
        manifest.pop('format_version')
        manifest.pop('image_selection_version')
        manifest.pop('timing_version')
        for image in manifest['slow_images']:
            old_path = legacy / image['path']
            image['path'] = f"slowest/case_{image['case_id']}.png"
            image.pop('passed')
            old_path.rename(legacy / image['path'])
        (legacy / 'slowest' / 'success').rmdir()
        inputs = load(legacy / 'inputs.json')
        inputs.pop('timing_version')
        MODULE.write_json(legacy / 'inputs.json', inputs)
        manifest['inputs_sha256'] = MODULE.digest(legacy / 'inputs.json')
        MODULE.write_json(legacy / 'manifest.json', manifest)
        (legacy / 'paths.csv').write_text('historical export\n')
        before = {path.relative_to(legacy): path.read_bytes() for path in legacy.rglob('*') if path.is_file()}
        self.assertEqual(MODULE.read_records(legacy), records)
        self.assertEqual(MODULE.main(['--summarize', str(legacy)]), 0)
        self.assertIn('历史计时口径', (legacy / 'summary.md').read_text())
        self.assertIn('历史慢样例', (legacy / 'summary.md').read_text())
        self.assertEqual(set(before), {path.relative_to(legacy) for path in legacy.rglob('*') if path.is_file()})
        for path, content in before.items():
            if str(path) not in ('summary.md', 'manifest.json'):
                self.assertEqual((legacy / path).read_bytes(), content)
        self.assert_replay(legacy, 2)
        rerun = self.root / 'rerun'
        self.run_script(rerun, '--rerun', legacy, '--from-case', 2, '--headless')
        self.assertEqual([row['case_id'] for row in MODULE.read_rows(rerun)], ['2', '3'])
        self.assertEqual(MODULE.read_records(rerun)[2]['path'], records[2]['path'])
        self.assert_compact(rerun)

    def test_record_corruption_is_not_silently_completed(self):
        original = self.root / 'original'
        self.run_script(original, '--map', self.image(), '--count', 2, '--seed', 42)
        lines = (original / 'records.jsonl').read_text().splitlines(keepends=True)
        variants = {
            'duplicate': ''.join(lines + [lines[0]]),
            'middle_damage': '{broken\n' + lines[1],
            'last_damage': lines[0] + '{broken\n',
            'missing': lines[0],
            'truncated_required': lines[0] + lines[1][:20],
            'invalid_shape': lines[0] + '[]\n',
        }
        for name, content in variants.items():
            with self.subTest(name=name):
                directory = self.root / name
                shutil.copytree(original, directory)
                (directory / 'records.jsonl').write_text(content)
                self.assertEqual(MODULE.main(['--summarize', str(directory)]), 2)
                manifest = load(directory / 'manifest.json')
                self.assertEqual(manifest['status'], 'incomplete')
                self.assertIn('report_error', manifest)
                self.assertIn('记录完整性错误', (directory / 'summary.md').read_text())
        with (original / 'records.jsonl').open('a') as stream:
            stream.write('{"case_id":3')
        self.assertEqual(MODULE.main(['--summarize', str(original)]), 0)
        self.assertEqual(len(MODULE.read_records(original)), 2)
        self.assert_compact(original)
        (original / 'records.jsonl').write_bytes(''.join(lines).encode() + b'{"reason":"\xe4')
        self.assertEqual(MODULE.main(['--summarize', str(original)]), 0)
        self.assertEqual(len(MODULE.read_records(original)), 2)

    def test_result_counts_and_versions_are_checked(self):
        original = self.root / 'original'
        self.run_script(original, '--map', self.image(), '--count', 2, '--seed', 42)
        for name in ('missing_csv', 'duplicate_csv', 'missing_records', 'unknown_version', 'mismatched_record'):
            with self.subTest(name=name):
                directory = self.root / name
                shutil.copytree(original, directory)
                if name == 'missing_csv':
                    (directory / 'results.csv').unlink()
                elif name == 'duplicate_csv':
                    with (directory / 'results.csv').open('a') as stream:
                        stream.write((original / 'results.csv').read_text().splitlines(keepends=True)[1])
                elif name == 'missing_records':
                    (directory / 'records.jsonl').unlink()
                elif name == 'unknown_version':
                    manifest = load(directory / 'manifest.json')
                    manifest['format_version'] = 999
                    MODULE.write_json(directory / 'manifest.json', manifest)
                else:
                    records = MODULE.read_records(directory)
                    records[1]['reason'] = 'different reason'
                    (directory / 'records.jsonl').write_text(''.join(json.dumps(record)+'\n' for record in records.values()))
                self.assertEqual(MODULE.main(['--summarize', str(directory)]), 2)
                self.assertEqual(load(directory / 'manifest.json')['status'], 'incomplete')
                self.assertEqual(MODULE.main(['--summarize', str(directory)]), 2)

    def test_default_pressure_tests_are_random_only(self):
        output = self.root / 'default'
        self.run_script(output, '--count', 3, '--seed', 42)
        self.assert_compact(output)
        self.assertEqual([case['group'] for case in load(output / 'inputs.json')['cases']], ['random']*3)
        self.assertEqual([row['case_id'] for row in MODULE.read_rows(output)], ['1', '2', '3'])
        for options in ((), ('--map', str(self.image())), ('--suite', 'random')):
            with self.subTest(options=options):
                result = self.direct('--mode', 'batch', '--count', 3, '--seed', 42, *options)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn('suite=random', result.stdout)
                self.assertEqual(result.stdout.count('group=random'), 3)
                self.assertIn('completed=3', result.stdout)
        rejected = self.root / 'rejected'
        result = self.run_script(rejected, '--suite', 'existing', expected=2)
        self.assertIn('手动演示', result.stderr)
        self.assertFalse(rejected.exists())
        for options in (('--mode', 'batch', '--suite', 'existing'), ('--suite', 'existing', '--mode', 'batch')):
            result = self.direct(*options)
            self.assertEqual(result.returncode, 2)
            self.assertIn('--mode demo', result.stderr)
        for options in ((), ('--suite', 'existing')):
            result = self.direct('--count', 0, '--case-id', 10, *options)
            self.assertEqual(result.returncode, 2)
            self.assertIn('Unknown case ID: 10', result.stderr)

    def test_historical_mixed_inputs_preserve_motion_and_fixed_records(self):
        template = self.root / 'template'
        self.run_script(template, '--map', self.image(), '--count', 1, '--seed', 42)
        inputs = load(template / 'inputs.json')
        base = inputs['cases'][0]
        cases = []
        for case_id, (group, backend) in enumerate((('kinodynamic', 'KinodynamicAstar'), ('speed', 'Close'),
                                                   ('speed', 'OSQPCorridor'), ('fixed', 'OSQPCorridor'), ('random', 'OSQPCorridor')), 1):
            case = copy.deepcopy(base)
            case.update(id=case_id, group=group, backend=backend, start_x=.5, start_y=.5, end_x=2., end_y=1.)
            if group == 'speed':
                case['items'] = [dict(x=position[0], y=position[1], vx=0., vy=0., use_velocity=1,
                                      auto_corridor=1, corridor=[position[0], position[1], position[0], position[1]])
                                 for position in ((case['start_x'], case['start_y']), (case['end_x'], case['end_y']))]
            cases.append(case)
        inputs.update(suite='existing', cases=cases)
        historical = self.root / 'historical'
        historical.mkdir()
        shutil.copyfile(template / 'map.png', historical / 'map.png')
        MODULE.write_json(historical / 'inputs.json', inputs)
        manifest = load(template / 'manifest.json')
        manifest.update(status='interrupted', expected_cases=5, completed_cases=0,
                        inputs_sha256=MODULE.digest(historical / 'inputs.json'))
        manifest.pop('format_version')
        manifest.pop('completion')
        MODULE.write_json(historical / 'manifest.json', manifest)
        self.assertEqual(MODULE.main(['--summarize', str(historical)]), 0)
        self.assertIn('历史混合测试，包含非随机示例', (historical / 'summary.md').read_text())
        output = self.root / 'mixed'
        self.run_script(output, '--rerun', historical, '--headless')
        self.assert_compact(output)
        records = MODULE.read_records(output)
        self.assertEqual(load(output / 'inputs.json')['cases'], cases)
        self.assertEqual(len(records), 5)
        self.assertEqual({record['group'] for record in records.values()}, {'kinodynamic', 'speed', 'fixed', 'random'})
        self.assertIn('历史混合测试，包含非随机示例', (output / 'summary.md').read_text())
        self.assertEqual(sum(int(row['次数']) for passed in (True, False) for row in self.timing_rows(output, passed)
                             if row['阶段']=='单例总耗时'), 5)
        self.assert_timing_statistics(output)
        self.assertTrue(records[1]['motion'])
        self.assertEqual(len(records[1]['motion']), len(records[1]['path']))
        for motion in records[1]['motion']:
            self.assertEqual(set(motion), {'vx', 'vy', 'ax', 'ay', 't'})
        self.assert_replay(output, 1)
        rerun = self.root / 'random-from-mixed'
        self.run_script(rerun, '--rerun', output, '--case-id', 5, '--headless')
        self.assertNotIn('历史混合测试', (rerun / 'summary.md').read_text())

    def test_time_seed_and_bad_inputs(self):
        import time
        start = int(time.time())
        output = self.root / 'timeseed'
        self.run_script(output, '--map', self.image(width=30, height=20), '--count', 1)
        seed = load(output / 'manifest.json')['seed']
        self.assertTrue(start <= seed <= int(time.time()))
        for options in (('--resolution', 'nan'), ('--seed', '-1'), ('--count', '-1'),
                        ('--mode', 'unknown'), ('--resolution', '0'), ('--map', '/missing/map.png'),
                        ('--slow-images', '-1'), ('--slow-images', '1.5'), ('--slow-images', '2x')):
            self.assertEqual(self.direct(*options).returncode, 2)
        bad = self.root / 'occupied'
        self.run_script(bad, '--map', self.image('empty.pgm', occupied=True), '--count', 1, expected=2)
        self.assertEqual(load(bad / 'manifest.json')['status'], 'failed')
        self.assertEqual(MODULE.read_rows(bad), [])

    def test_slow_images_count_disabled_and_rendered_paths(self):
        image = self.image()
        for count in (0, 1, 3, 20):
            with self.subTest(count=count):
                output = self.root / f'images-{count}'
                self.run_script(output, '--map', image, '--count', 8, '--seed', 42, '--slow-images', count)
                self.assert_compact(output)
                manifest = load(output / 'manifest.json')
                self.assertEqual(len(manifest['slow_images']), min(count, 8))
                if count:
                    width, height, pixels = png_pixels(output / manifest['slow_images'][0]['path'])
                    self.assertEqual((width, height), (640, 156))
                    self.assertTrue(any(red > 100 and green < 80 and blue < 80 for red, green, blue in pixels))
                    self.assertIn((0, 200, 0), pixels)
                    self.assertIn((0, 0, 255), pixels)
                else:
                    self.assertFalse((output / 'slowest').exists())
                    self.assertIn('图片保存已关闭', (output / 'summary.md').read_text())
        rejected = self.root / 'negative-images'
        self.run_script(rejected, '--slow-images', -1, expected=2)
        self.assertFalse(rejected.exists())
        for count in (0, 2):
            output = self.root / f'direct-{count}'
            result = self.direct('--mode', 'batch', '--map', image, '--count', 8, '--seed', 42,
                                 '--output', output, '--slow-images', count)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(len(list((output / 'slowest').rglob('*.png'))), count)
            rows = sorted(MODULE.read_rows(output), key=lambda row: (-float(row['total_ms']), int(row['case_id'])))
            self.assertEqual({path.name for path in (output / 'slowest').rglob('*.png')},
                             {f"case_{row['case_id']}.png" for row in rows[:count]})

    def test_missing_image_is_reported_without_losing_records(self):
        output = self.root / 'missing-image'
        self.run_script(output, '--map', self.image(), '--count', 3, '--seed', 42)
        manifest = load(output / 'manifest.json')
        (output / manifest['slow_images'][0]['path']).unlink()
        self.assertEqual(MODULE.main(['--summarize', str(output)]), 2)
        manifest = load(output / 'manifest.json')
        self.assertEqual(manifest['status'], 'failed')
        self.assertIn('Missing slow-case image', manifest['image_error'])
        self.assertEqual(len(MODULE.read_records(output)), 3)
        self.assertIn('图片保存错误', (output / 'summary.md').read_text())

    def test_slow_image_ranking_ties_and_invalid_points(self):
        rows = [dict(case_id=str(case_id), total_ms=str(total), passed=passed)
                for case_id, total, passed in ((3, 10, '1'), (2, 20, '0'), (1, 20, '1'), (4, 30, '0'), (5, 40, '0'))]
        points = [dict(x=0., y=0.), dict(x=1., y=1.)]
        records = {case_id: dict(front=points, path=[]) for case_id in (1, 2, 3)}
        records[4] = dict(front=[], path=[])
        records[5] = dict(front=[points[0], dict(x=float('nan'), y=0.)], path=[])
        self.assertEqual([row['case_id'] for row in MODULE.slow_image_cases(rows, records, 5)], ['1', '2', '3'])
        self.assertEqual([row['case_id'] for row in MODULE.slow_image_cases(rows, records, 2)], ['1', '2'])
        self.assertEqual([row['case_id'] for row in MODULE.slow_image_cases(rows, records, 1, True)], ['1'])
        self.assertEqual([row['case_id'] for row in MODULE.slow_image_cases(rows, records, 1, False)], ['2'])

    def test_failed_cases_with_paths_are_saved(self):
        output = self.root / 'failed-paths'
        self.run_script(output, '--count', 20, '--seed', 42, '--max-iterations', 1,
                        '--time-limit', '0.000000001', '--slow-images', 20)
        self.assert_compact(output)
        self.assert_timing_statistics(output)
        records = MODULE.read_records(output)
        saved = {image['case_id'] for image in load(output / 'manifest.json')['slow_images']}
        self.assertTrue(any(not records[case_id]['passed'] for case_id in saved))
        for case_id, record in records.items():
            if record['reason'] == 'frontend_failure':
                self.assertNotIn(case_id, saved)

    def test_independent_outcome_image_limits_and_terminal_statistics(self):
        output = self.root / 'outcome-limits'
        result = self.run_script(output, '--count', 40, '--seed', 42, '--slow-images', 2)
        self.assert_compact(output)
        self.assert_timing_statistics(output)
        manifest = load(output / 'manifest.json')
        for passed, group in ((True, 'success'), (False, 'failure')):
            images = [image for image in manifest['slow_images'] if image['passed'] == passed]
            self.assertEqual(len(images), 2)
            self.assertEqual([image['rank'] for image in images], [1, 2])
            self.assertTrue(all(f'slowest/{group}/' in image['path'] for image in images))
            rows = [row for row in MODULE.read_rows(output) if row['passed'] == str(int(passed))]
            for stage in MODULE.STAGES:
                count = sum(bool(row[stage]) for row in rows)
                self.assertIn(f'outcome={group} stage={stage} count={count} ', result.stdout)
        direct = self.root / 'direct-outcome-limits'
        executed = self.direct('--mode', 'batch', '--count', 40, '--seed', 42, '--slow-images', 2, '--output', direct)
        self.assertEqual(executed.returncode, 0, executed.stderr)
        records = {record['case_id']: record for record in map(json.loads, (direct / 'records.jsonl').read_text().splitlines())}
        for passed, group in ((True, 'success'), (False, 'failure')):
            candidates = MODULE.slow_image_cases(MODULE.read_rows(direct), records, 2, passed)
            self.assertEqual({path.name for path in (direct / 'slowest' / group).glob('*.png')},
                             {f"case_{row['case_id']}.png" for row in candidates})

    def test_exception_after_initialization_preserves_timing(self):
        template = self.root / 'exception-template'
        self.run_script(template, '--map', self.image(), '--count', 1, '--seed', 42)
        inputs = load(template / 'inputs.json')
        inputs['cases'][0].update(group='speed', backend='Close', items=[])
        snapshot = self.root / 'invalid-speed.json'
        MODULE.write_json(snapshot, inputs)
        output = self.root / 'exception'
        executed = self.direct('--mode', 'batch', '--inputs', snapshot, '--output', output)
        self.assertEqual(executed.returncode, 2, executed.stderr)
        row = MODULE.read_rows(output)[0]
        self.assertEqual(row['reason'], 'exception:invalid_speed_items')
        self.assertGreater(float(row['initialize_ms']), 0)
        self.assertGreaterEqual(float(row['total_ms']), 0)
        self.assertTrue(all(row[stage] == '' for stage in MODULE.STAGES[1:-1]))
        self.assertEqual(load(output / 'inputs.json')['timing_version'], 2)
        record = json.loads((output / 'records.jsonl').read_text())
        self.assertEqual(record['total_ms'], float(row['total_ms']))
        self.assertIn('outcome=failure stage=initialize_ms count=1 ', executed.stdout)
        self.assertIn('outcome=failure stage=total_ms count=1 ', executed.stdout)

    def test_group_image_error_does_not_block_other_group(self):
        output = self.root / 'one-group-image-error'
        original_write = MODULE.write_json

        def block_success(path, data):
            original_write(path, data)
            if path.name == 'manifest.json' and data['status'] == 'running':
                (path.parent / 'slowest').mkdir()
                (path.parent / 'slowest' / 'success').write_text('not a directory')

        with mock.patch.object(MODULE, 'write_json', side_effect=block_success), mock.patch.object(MODULE.sys, 'stdout'):
            self.assertEqual(MODULE.main(['--executable', str(OPTIONS.executable.resolve()), '--count', '40',
                                         '--seed', '42', '--slow-images', '2', '--output-dir', str(output)]), 2)
        self.assertEqual(len(MODULE.read_rows(output)), 40)
        self.assertEqual(len(list((output / 'slowest' / 'failure').glob('*.png'))), 2)
        self.assertIn('success:', load(output / 'manifest.json')['image_error'])

    def test_image_write_failure_preserves_all_results(self):
        image = self.image()
        output = self.root / 'image-error'
        original_write = MODULE.write_json

        def block_images(path, data):
            original_write(path, data)
            if path.name == 'manifest.json' and data['status'] == 'running':
                (path.parent / 'slowest').write_text('not a directory')

        with mock.patch.object(MODULE, 'write_json', side_effect=block_images):
            self.assertEqual(MODULE.main(['--executable', str(OPTIONS.executable.resolve()), '--map', str(image),
                                         '--count', '4', '--seed', '42', '--output-dir', str(output)]), 2)
        manifest = load(output / 'manifest.json')
        self.assertEqual(manifest['status'], 'failed')
        self.assertIn('image_error', manifest)
        self.assertEqual(manifest['completed_cases'], 4)
        self.assertEqual(len(MODULE.read_records(output)), 4)
        self.assertEqual(manifest['completion']['completed'], 4)
        self.assertFalse((output / 'completion.json').exists())
        self.assertIn('图片保存错误', (output / 'summary.md').read_text())
        self.assertEqual(MODULE.main(['--summarize', str(output)]), 2)

    def test_saved_replay_selection_and_summary_without_completed_run(self):
        directory = self.root / 'partial'
        directory.mkdir()
        manifest = {'status': 'interrupted'}
        rows = MODULE.summarize(directory, manifest)
        self.assertEqual(rows, [])
        self.assertIn('interrupted', (directory / 'summary.md').read_text())
        self.assertEqual(len(self.timing_rows(directory)), 7)
        self.assertTrue(all(row['次数'] == '0' and row['平均 ms'] == '—' for row in self.timing_rows(directory)))
        inputs = {'cases': [{'id': 1}, {'id': 2}, {'id': 3}]}
        selected = MODULE.selected_cases(inputs, argparse.Namespace(failed_only=True, case_id=None, from_case=2),
                                        [{'case_id': '1', 'passed': '0'}, {'case_id': '3', 'passed': '0'}])
        self.assertEqual(selected, [{'id': 3}])

    def test_interruption_preserves_partial_results(self):
        output = self.root / 'interrupted'
        command = [sys.executable, '-B', str(ROOT/'scripts/run_benchmark.py'),
                   '--executable', str(OPTIONS.executable.resolve()), '--map', str(self.image()),
                   '--count', '2000', '--seed', '42', '--output-dir', str(output)]
        process = subprocess.Popen(command, env=self.environment, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        try:
            deadline = time.monotonic()+20
            while time.monotonic()<deadline and process.poll() is None:
                if len(MODULE.read_rows(output)) >= 2:
                    break
                time.sleep(.01)
            self.assertIsNone(process.poll(), 'Benchmark finished before interruption test')
            process.send_signal(signal.SIGINT)
            _, errors = process.communicate(timeout=15)
            self.assertEqual(process.returncode, 130, errors)
            manifest = load(output/'manifest.json')
            self.assertEqual(manifest['status'], 'interrupted')
            self.assertGreater(manifest['completed_cases'], 0)
            self.assertLess(manifest['completed_cases'], 2000)
            self.assertTrue((output/'summary.md').is_file())
            self.assertFalse((output / 'run.log').exists())
            self.assertTrue((output / 'map.png').is_file())
            self.assertLessEqual(len(manifest['slow_images']), 10)
            self.assertTrue(manifest['slow_images'])
            self.assertFalse(list((output / 'slowest').rglob('*.tmp.png')))
            rows = {int(row['case_id']): row for row in MODULE.read_rows(output)}
            self.assertEqual(manifest['slow_images'], sorted(manifest['slow_images'],
                             key=lambda image: (not image['passed'], -image['total_ms'], image['case_id'])))
            for image in manifest['slow_images']:
                png_pixels(output / image['path'])
                self.assertEqual(image['total_ms'], float(rows[image['case_id']]['total_ms']))
            records = MODULE.read_records(output)
            for row in MODULE.read_rows(output):
                self.assertEqual(records[int(row['case_id'])]['case_id'], int(row['case_id']))
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()


if __name__ == '__main__':
    unittest.main()
