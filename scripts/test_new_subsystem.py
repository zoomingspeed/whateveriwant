"""Exercise the CLI against isolated copies of the three wiring targets."""
import html
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HEADER = 'src/main/include/RobotContainer.hpp'
SOURCE = 'src/main/cpp/RobotContainer.cpp'


class GeneratorTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for path in (HEADER, SOURCE, 'build.gradle'):
            (self.root / path).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / path, self.root / path)

    def snapshot(self):
        return {p: p.read_bytes() for p in self.root.rglob('*') if p.is_file()}

    def generate(self, *args, fail=False):
        result = subprocess.run([sys.executable, ROOT / 'scripts/new_subsystem.py',
                                 '--output-root', self.root, *args], capture_output=True, text=True)
        self.assertEqual(result.returncode != 0, fail, result.stderr)
        return result.stdout

    def test_wire(self):
        for kind in ('turret', 'flywheel', 'roller', 'pivot', 'elevator', 'sensor', 'vision', 'superstructure'):
            with self.subTest(kind=kind):
                name = 'Demo' + kind.title()
                args = ['--type', kind, '--name', name, '--wire']
                if kind == 'turret':
                    args += ['--vendor', 'sparkmax', '--id', '33', '--follower-id', '34']
                before = self.snapshot()
                diff = self.generate(*args)
                self.assertEqual(before, self.snapshot())
                for path in (HEADER, SOURCE, 'build.gradle'):
                    self.assertIn('+++ b/' + path, diff)
                self.generate(*args, '--apply')
                self.assertIn(name + 'Subsystem.hpp', (self.root / HEADER).read_text())
                self.assertIn('demo' + kind.title() + 'Subsystem.', (self.root / SOURCE).read_text())
                build = (self.root / 'build.gradle').read_text()
                main, suite = build.split('wpilibUserProgramCatch2Test(')
                self.assertNotIn(name, main)
                for test in self.root.glob('src/test/cpp/*Test.cpp'):
                    self.assertEqual(suite.count(test.name), 1)
                after = self.snapshot()
                self.generate(*args, '--apply', fail=True)
                self.assertEqual(after, self.snapshot())
        turret = (self.root / 'src/main/cpp/subsystems/DemoTurretSubsystem.cpp').read_text()
        for device in (35, 36):
            self.assertIn(f'CANcoderIO>({device}, bus)', turret)
        wheel = (self.root / 'src/main/cpp/subsystems/DemoFlywheelSubsystem.cpp').read_text()
        self.assertIn('FlywheelPreset(config)', wheel)
        self.assertIn('preset.Roller("/Subsystems/DemoFlywheel")', wheel)

    def test_validation_before_writes(self):
        before = self.snapshot()
        for flags in (['--id', '5', '--follower-id', '5'], ['--ratio', 'nan'], ['--ratio', '0'],
                      ['--ratio', '-1'], ['--apply'], ['--name', '../bad'], ['--profile', 'exponential'],
                      ['--thermal-cutoff', 'nan'], ['--thermal-cutoff', 'inf'], ['--thermal-cutoff', '-5'],
                      ['--thermal-cutoff', '0'], ['--vendor', 'sparkmax', '--motor', 'krakenx60']):
            self.generate('--type', 'turret', '--name', 'Table', *flags, fail=True)
        self.generate('--type', 'sensor', '--name', 'Gate', '--thermal-cutoff', '80', fail=True)
        self.generate('--type', 'pivot', '--name', 'Gate', '--profile', 'other', fail=True)
        self.assertEqual(before, self.snapshot())
        (self.root / SOURCE).write_text('missing anchor')
        before = self.snapshot()
        self.generate('--type', 'flywheel', '--name', 'Wheel', '--wire', '--apply', fail=True)
        self.assertEqual(before, self.snapshot())

    def test_motor_options(self):
        for kind, unit in [('pivot', 'turns'), ('elevator', 'meters')]:
            args = ['--name', 'Demo' + kind, '--type', kind, '--motor', 'minion', '--thermal-cutoff', '82.5',
                    '--profile', 'exponential', '--follower-id', '40', '--wire']
            diff = self.generate(*args)
            for snippet in ['config.thermalCutoff = wpi::units::celsius_t{82.5};', 'DCMotor::Minion(2)',
                            'MotorArrangementValue::Minion_JST', f'ExponentialProfileConfig<wpi::units::{unit}>',
                            '.maxVoltage = 12_V', '.kV = 12_V /', '.kA = 12_V /']:
                self.assertIn(snippet, diff)
            self.generate(*args, '--apply')
        default = ['--name', 'Plain', '--type', 'pivot', '--wire']
        self.assertEqual(self.generate(*default), self.generate(*default, '--profile', 'trapezoidal'))
        self.assertNotIn('thermalCutoff', self.generate(*default))

    def test_ramps(self):
        before = self.snapshot()
        base = ['--type', 'roller', '--name', 'Drum']
        for mode in ('open', 'closed'):
            flag = f'--{mode}-loop-ramp'
            for invalid in ('-0.01', '5.01', 'nan', 'inf', '-inf', 'bad'):
                self.generate(*base, flag, invalid, fail=True)
            for kind in ('sensor', 'vision'):
                self.generate('--name', 'NoMotor', '--type', kind, flag, '1', fail=True)
            self.assertEqual(self.generate(*base, '--wire'), self.generate(*base, '--wire', flag, '0'))
            diff = self.generate(*base, '--wire', flag, '5')
            self.assertIn(f'config.{mode}LoopRampPeriod = wpi::units::second_t{{5.0}};', diff)
            self.assertEqual(diff.count('LoopRampPeriod'), 1)
        self.assertEqual(before, self.snapshot())

    def test_browser_parity(self):
        # Exercise the actual offline document, including its input handlers, without WebDriver.
        chrome = next((path for path in [os.getenv('CHROME_BIN'), shutil.which('chromium'),
                       shutil.which('google-chrome'), r'C:\Program Files\Google\Chrome\Application\chrome.exe',
                       r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe'] if path and Path(path).is_file()), None)
        if not chrome:
            self.skipTest('Set CHROME_BIN to run headless browser parity')
        page = (ROOT / 'tools/subsystem-generator.html').read_text(encoding='utf-8')
        harness = r'''<script>
        const results = [];
        function input(id,v) { $(id).value=v; $(id).dispatchEvent(new Event('input',{bubbles:true})); }
        for (const kind of Object.keys(starters)) {
          input('kind',kind);
          for (const model of ratios[kind] ? Object.keys(models) : ['neo']) {
            input('model',model);
            for (const optional of ratios[kind] ? [false,true] : [false]) {
              $('base').value='Demo'+results.length;
              $('leader').value='33'; $('follower').value=optional?'34':'';
              $('cutoff').value=optional?'82.5':''; $('profile').value=optional?'exponential':'trapezoidal';
              $('openRamp').value=optional?'0.125':''; $('closedRamp').value=optional?'5':'0';
              $('ratio').value=optional?'12.25':ratios[kind];
              input('notes',optional?'Check zero °C':'');
              if ($('error').textContent || !files.length) throw Error('Invalid preview');
              if (['roller','pivot','flywheel','turret','elevator'].includes(kind)) {
                const route = {pivot:'arm',elevator:'linear',flywheel:'flywheel',roller:'motors',turret:'motors'}[kind];
                const link = $('recalc');
                if (link.href !== 'https://www.reca.lc/'+route || link.target !== '_blank' || !link.relList.contains('noopener'))
                  throw Error('Incorrect ReCalc link for '+kind);
                const sim=simulate(kind);
                if ($('physics').hidden || $('graph').hidden || !sim || sim.samples.length!==601 ||
                    !sim.samples.flat().every(Number.isFinite) || sim.peak<=0 || $('badges').children.length!==4)
                  throw Error('Invalid simulation: '+kind);
              } else if (!$('physics').hidden) throw Error('Unexpected graph');
              results.push([$('command').textContent,files]);
            }
          }
        }
        input('kind','roller'); input('model','krakenx60'); input('follower','');
        for (const loop of ['open','closed']) {
          input('loop',loop);
          const id = loop+'Ramp';
          input(id,'0');
          const fast = simulate('roller').samples[1][2];
          input(id,'5');
          if (!(simulate('roller').samples[1][2] < fast) || !$('command').textContent.includes('--'+loop+'-loop-ramp 5.0'))
            throw Error('Missing ramp response: '+loop);
          for (const invalid of ['-0.1','5.01','NaN','Infinity','1e999']) {
            input(id,invalid);
            if (files.length || !$('graph').hidden || $('command').textContent) throw Error('Invalid ramp accepted');
          }
          input(id,'');
        }
        input('kind','pivot'); input('model','krakenx60'); input('follower','');
        input('profile','trapezoidal');
        const trap = simulate('pivot');
        input('profile','exponential');
        const exp = simulate('pivot');
        if (trap.samples[60][0] === exp.samples[60][0]) throw Error('Profile did not change the reference');
        const original = $('command').textContent;
        input('mass','5');
        if (simulate('pivot').margin >= exp.margin || original !== $('command').textContent)
          throw Error('Preview load must change the stall margin but not generated code');
        input('cutoff','0');
        if (files.length || !$('graph').hidden || $('command').textContent) throw Error('Invalid cutoff accepted');
        document.body.replaceChildren(document.createElement('pre'));
        document.body.firstChild.textContent=JSON.stringify(results);
        </script>'''
        browser = self.root / 'browser.html'
        browser.write_text(page.replace('</html>', harness + '</html>'), encoding='utf-8')
        dump = self.root / 'dom.txt'
        with dump.open('wb') as output:
            subprocess.run([chrome, '--headless=new', '--disable-gpu', '--no-first-run', '--disable-background-networking',
                            '--no-default-browser-check', '--user-data-dir=' + str(self.root / 'profile'),
                            '--dump-dom', browser.as_uri()], stdout=output, stderr=subprocess.DEVNULL,
                           timeout=180, check=True)
        match = re.search(r'<pre>(\[.*\])</pre>', dump.read_text(encoding='utf-8'))
        self.assertIsNotNone(match, 'Browser did not finish the generator harness')
        cases = json.loads(html.unescape(match[1]))
        self.assertEqual(len(cases), 62)
        for command, previews in cases:
            with self.subTest(command=command):
                self.assertTrue(command.endswith(' --wire'))
                wiring = self.generate(*command.split()[2:-1])
                for _, path, content in previews:
                    if path == 'RobotContainer.txt':
                        self.assertEqual(wiring, ''.join(line for line in content.splitlines(True) if not line.startswith('//')))
                    else:
                        self.assertEqual((self.root / path).read_text(encoding='utf-8'), content, path)

    def test_manual_default(self):
        before = self.snapshot()
        output = self.generate('--type', 'flywheel', '--name', 'Wheel')
        self.assertIn('wheelSubsystem.SpinCommand()', output)
        for path, data in before.items():
            self.assertEqual(path.read_bytes(), data)
        self.assertEqual(len(self.snapshot()), len(before) + 3)


if __name__ == '__main__':
    unittest.main()