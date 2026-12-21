#!/usr/bin/env python3
"""Generate Team 7174 C++ from the same starters that Catch2 exercises."""
import argparse
import base64
import difflib
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STARTERS = dict(roller='Intake', pivot='Pivot', elevator='Elevator', sensor='Gate',
                vision='Vision', superstructure='Superstructure', turret='Turret', flywheel='Intake')
MODELS = dict(talonfx='KrakenX60', talonfxs='NEO', sparkflex='NeoVortex', sparkmax='NEO')
MOTORS = dict(krakenx60='KrakenX60', krakenx44='KrakenX44', neovortex='NeoVortex', neo='NEO', minion='Minion')
CONTROLLERS = dict(krakenx60='talonfx', krakenx44='talonfx', neovortex='sparkflex', neo='sparkmax', minion='talonfxs')
RATIOS = dict(roller=4., pivot=20., elevator=10., superstructure=4., turret=20., flywheel=1.)


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name', help='base name, e.g. Wrist')
    parser.add_argument('--notes64', help='UTF-8 header comments encoded by the offline generator')
    parser.add_argument('--type', choices=STARTERS)
    parser.add_argument('--vendor', choices=MODELS)
    parser.add_argument('--id', type=int)
    parser.add_argument('--follower-id', type=int)
    parser.add_argument('--bus', help='CTRE bus name or REV CAN_S0 through CAN_S4')
    parser.add_argument('--ratio', type=float, help='motor turns per output turn')
    parser.add_argument('--motor', choices=MOTORS, help='motor preset; defaults to the vendor starter')
    parser.add_argument('--thermal-cutoff', type=float, help='optional cutoff temperature in degrees Celsius')
    for loop in ('open', 'closed'):
        parser.add_argument(f'--{loop}-loop-ramp', type=float,
                            help='seconds from neutral to full output (0..5, default 0)')
    parser.add_argument('--profile', choices=('trapezoidal', 'exponential'), help='pivot or elevator only')
    parser.add_argument('--output-root', type=Path, default=ROOT)
    parser.add_argument('--wire', action='store_true', help='preview generation and project wiring as a diff')
    parser.add_argument('--apply', action='store_true', help='write the --wire preview')
    a = parser.parse_args()
    try:
        a.notes = base64.b64decode(a.notes64 or '', validate=True).decode('utf-8')
    except ValueError:
        parser.error('invalid encoded notes')
    if '\r' in a.notes or '\0' in a.notes:
        parser.error('invalid control character in notes')
    if a.apply and not a.wire:
        parser.error('--apply requires --wire')
    interactive = not (a.name and a.type)

    def ask(key, default, cast=str):
        value = getattr(a, key)
        if value is None and interactive:
            value = input(f'{key} [{default if default is not None else "none"}]: ').strip()
            try:
                value = cast(value) if value else default
            except ValueError:
                parser.error(f'invalid {key}')
        return default if value is None else value

    a.name = ask('name', 'Wrist')
    if not re.fullmatch('[A-Za-z][A-Za-z0-9]*', a.name):
        parser.error('use a letter followed by letters or digits')
    a.name = a.name[0].upper() + a.name[1:]
    if not a.type:
        a.type = input('/'.join(STARTERS) + ' [pivot]: ').strip() or 'pivot'
    if a.type not in STARTERS:
        parser.error('unknown subsystem type')
    if a.profile and a.type not in ('pivot', 'elevator'):
        parser.error('--profile requires pivot or elevator')
    if a.thermal_cutoff is not None and (not math.isfinite(a.thermal_cutoff) or a.thermal_cutoff <= 0):
        parser.error('thermal cutoff must be positive and finite')
    if a.type not in RATIOS:
        if any(x is not None for x in (a.vendor, a.id, a.follower_id, a.bus, a.ratio, a.motor,
                                      a.thermal_cutoff, a.open_loop_ramp, a.closed_loop_ramp)):
            parser.error('sensor and vision do not use motor flags')
        return a
    for loop in ('open', 'closed'):
        key = f'{loop}_loop_ramp'
        seconds = getattr(a, key)
        if seconds is not None and not (math.isfinite(seconds) and 0 <= seconds <= 5):
            parser.error(f'--{loop}-loop-ramp must be finite and in 0..5 seconds')
        setattr(a, key, seconds or 0.0)
    if a.motor:
        a.vendor = a.vendor or CONTROLLERS[a.motor]
        if a.vendor != CONTROLLERS[a.motor] and not (a.vendor == 'talonfxs' and a.motor == 'neo'):
            parser.error('incompatible motor and vendor')
    a.vendor = a.vendor or (input('/'.join(MODELS) + ' [talonfx]: ').strip() if interactive else '') or 'talonfx'
    if a.vendor not in MODELS:
        parser.error('unknown vendor')
    a.id = ask('id', 31, int)
    a.follower_id = ask('follower_id', None, int)
    a.ratio = ask('ratio', RATIOS[a.type], float)
    rev = a.vendor.startswith('spark')
    a.bus = ask('bus', 'CAN_S0' if rev else 'canivore')
    if not re.fullmatch(r'[A-Za-z0-9_.-]+', a.bus) or (rev and not re.fullmatch('CAN_S[0-4]', a.bus)):
        parser.error('invalid bus for this vendor')
    if not math.isfinite(a.ratio) or a.ratio <= 0:
        parser.error('ratio must be positive and finite')
    if a.id == a.follower_id or any(not 0 <= x <= 62 for x in (a.id, a.follower_id) if x is not None):
        parser.error('use distinct CAN IDs in 0..62')
    return a


def motor_source(source, kind, a):
    # Replace only the hardware block. Keep the tested physical plant and control logic.
    rev = a.vendor.startswith('spark')
    adapter = dict(talonfx='TalonFX', talonfxs='TalonFXS', sparkmax='SparkMax', sparkflex='SparkFlex')[a.vendor]
    vendor = 'rev' if rev else 'ctre'
    header = 'Spark' if rev else adapter
    source = re.sub(r'#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp".*?(?=\n#include ")',
                    f'#include "chargerlib/vendors/{vendor}/{header}MotorIO.hpp"\n#include <vector>', source, flags=re.S)
    source = source.replace('    constexpr int id = 31;\n', '')
    settings = f'config.gearRatio = {a.ratio};'
    for loop, seconds in [('open', a.open_loop_ramp), ('closed', a.closed_loop_ramp)]:
        if seconds:
            settings += f'\n    config.{loop}LoopRampPeriod = wpi::units::second_t{{{seconds}}};'
    if a.thermal_cutoff is not None:
        settings += f'\n    config.thermalCutoff = wpi::units::celsius_t{{{a.thermal_cutoff}}};'
    source = re.sub(r'config.gearRatio = [\d.]+;', settings, source)
    if a.profile == 'exponential':
        angular = kind == 'pivot'
        unit, velocity, acceleration = ('turns', '0.2_tps', '0.5_tr_per_s_sq') if angular else ('meters', '0.6_mps', '1_mps_sq')
        end = '.absoluteZeroOffset = zeroReading' if angular else '.positionTolerance = 0.01_m'
        model = (f',\n        // EDIT HERE: replace starter gains with measured output characteristics.\n'
                 f'        .exponentialProfile = chargerlib::ExponentialProfileConfig<wpi::units::{unit}>{{\n'
                 f'            .maxVoltage = 12_V, .kV = 12_V / {velocity}, .kA = 12_V / {acceleration}}}')
        source = source.replace(end + '};', end + model + '};')
    count = 1 if a.follower_id is None else 2
    source = source.replace('KrakenX60()', f'{MOTORS.get(a.motor, MODELS[a.vendor])}({count})')
    source = source.replace('    // EDIT HERE: use NeoVortex() instead for a Vortex motor, even in simulation.\n', '')
    block = f'        const wpi::CANPort port = wpi::CANPort::{a.bus};\n' if rev else ''
    if not rev or kind in ('pivot', 'turret'):
        bus = 'canivore' if rev else a.bus
        block += f'        const ::ctre::phoenix6::CANBus bus{{"{bus}"}};\n'
    args = f'port, {a.id}, config' if rev else f'{a.id}, bus, config'
    if count == 2 or a.vendor == 'talonfxs':
        follower = '' if count == 1 else f'{{{a.follower_id}, false}}'
        args += f', std::vector<chargerlib::MotorFollower>{{{follower}}}'
    if a.vendor == 'talonfxs':
        arrangement = 'Minion_JST' if a.motor == 'minion' else 'NEO_JST'
        args += f', ::ctre::phoenix6::signals::MotorArrangementValue::{arrangement}'
    block += f'        motor = std::make_unique<chargerlib::{vendor}::{adapter}MotorIO>({args});\n'
    ids = (i for i in range(33, 63) if i not in (a.id, a.follower_id))
    for field in {'pivot': ['encoder'], 'turret': ['encoderA', 'encoderB']}.get(kind, []):
        block += f'        {field} = std::make_unique<chargerlib::ctre::CANcoderIO>({next(ids)}, bus); // EDIT HERE\n'
    start = source.index('    if (wpi::RobotBase::IsReal()) {\n')
    end = source.index('    } else {', start)
    return source[:source.index('\n', start)+1] + block + source[end:]


def render(a):
    kind, name = a.type, a.name
    base = STARTERS[kind]
    old = 'ExampleCustomSensorIO' if kind == 'sensor' else f'Example{base}Subsystem'
    cls = name + 'Subsystem'
    files = {}
    for folder, ext in [('include', 'hpp'), ('cpp', 'cpp')]:
        directory = Path(folder) / 'subsystems'
        text = (ROOT / 'examples' / directory / f'{old}.{ext}').read_text(encoding='utf-8')
        if kind == 'flywheel':
            text = text.replace('RunIntake', 'Spin').replace('IntakeCommand', 'SpinCommand')
            if ext == 'cpp':
                text = text.replace('#include <algorithm>', '#include <algorithm>\n#include "chargerlib/mechanisms/MechanismPresets.hpp"')
                text = text.replace('    if (wpi::RobotBase::IsReal())',
                    '    const auto preset = chargerlib::FlywheelPreset(config);\n'
                    '    config = preset.motor;\n    if (wpi::RobotBase::IsReal())')
                text = text.replace('chargerlib::RollerConfig{"/Subsystems/Intake", 0.1_tps}',
                                    'preset.Roller("/Subsystems/Intake")')
                text = text.replace('0.1 turns/sec', 'the preset tolerance')
        if ext == 'cpp' and kind in RATIOS and kind != 'superstructure':
            text = motor_source(text, kind, a)
        text = text.replace(old, cls).replace('"Example' + base + '"', f'"{name}"')
        text = text.replace('/Subsystems/' + base, '/Subsystems/' + name).replace('"' + base + '/', '"' + name + '/')
        for suffix in (' motor', ' encoder', 'Calibration', ' angle not calibrated'):
            text = text.replace('"' + base + suffix, '"' + name + suffix)
        if kind == 'sensor':
            text = text.replace('example_sensor', name + '_sensor').replace('ExampleGateInputs', name + 'Inputs')
        if kind == 'superstructure':
            text = text.replace('ExampleIntakeSubsystem', name + 'RollerSubsystem').replace('ExamplePivotSubsystem', name + 'ArmSubsystem')
        if ext == 'hpp' and a.notes:
            notes = (re.sub(r'\\\s*$', '', line) for line in a.notes.split('\n'))
            text = ''.join(f'// Note: {line}\n' for line in notes) + text
        if ext == 'hpp' and kind in RATIOS and kind != 'superstructure' and (a.open_loop_ramp or a.closed_loop_ramp):
            text = (f'// Motor ramps (s): open {a.open_loop_ramp}, closed {a.closed_loop_ramp}.\n' + text)
        files[Path('src/main') / directory / f'{cls}.{ext}'] = text

    qualified = (name + '_sensor' if kind == 'sensor' else 'subsystems') + '::' + cls
    member = name[0].lower() + name[1:] + 'Subsystem'
    include = f'#include "subsystems/{cls}.hpp"'
    declaration = f'{qualified} {member}{{batterySim}};'
    setup = '    chargerlib::BatterySimManager battery;\n    Subject subject{battery};'
    if kind == 'sensor':
        declaration = f'{qualified} {member};'
        setup = '    Subject subject;\n    subject.SetSimInputs({true, false});'
        check = 'subject.GetInputs().entryBlocked'
        binding = f'{member}.SetName("{name}");'
    elif kind == 'vision':
        declaration = f'using {name}Camera = {qualified}; {name}Camera {member}{{[this] {{ auto s = drivetrain.GetState(); return {name}Camera::Motion{{s.Pose, s.Velocity.omega}}; }}, [this](auto pose, auto time, auto noise) {{ drivetrain.AddVisionMeasurement(pose, ctre::phoenix6::utils::GetCurrentTime() - ({name}Camera::NtNow() - time), noise); }}}};'
        binding = f'{member}.SetName("{name}");'
        setup = '''    int accepted = 0;
    Subject subject{[] { return Subject::Motion{}; }, [&](auto, auto, auto) { ++accepted; },
        std::vector<Subject::CameraConfig>{{"front"}}, [] { return wpi::units::second_t{10}; }};'''
        check = 'accepted == 1'
    else:
        if kind == 'superstructure':
            # Generate real dependencies, never include test-only headers from robot code.
            arm_id = next(i for i in range(32, 63) if i not in (a.id, a.follower_id, 33))
            for child, suffix in [('roller', 'Roller'), ('pivot', 'Arm')]:
                options = argparse.Namespace(**vars(a))
                options.name, options.type = name + suffix, child
                if child == 'pivot':
                    options.id, options.follower_id, options.ratio = arm_id, None, 20.
                files.update(render(options)[0])
            deps = f'subsystems::{name}RollerSubsystem {member}Roller{{batterySim}}; subsystems::{name}ArmSubsystem {member}Arm{{batterySim}};'
            declaration = f'{deps} {qualified} {member}{{{member}Roller, {member}Arm}};'
            setup = '    chargerlib::BatterySimManager batterySim;\n    ' + deps + f'\n    Subject subject{{{member}Roller, {member}Arm}};'
        action, check = {
            'roller': ('IntakeCommand()', 'subject.Inputs().connected'),
            'flywheel': ('SpinCommand()', 'subject.Inputs().connected'),
            'turret': ('GoToAngleCommand(wpi::units::turn_t{0.1})', 'subject.IsCalibrated()'),
            'pivot': ('GoToAngleCommand(wpi::units::turn_t{0.1})', 'subject.IsCalibrated()'),
            'elevator': ('GoToHeightCommand(wpi::units::meter_t{0.4})', '!subject.AtGoal()'),
            'superstructure': ('ScoreWhenReadyCommand()', 'subject.State() == Subject::SystemState::kIdle')
        }[kind]
        binding = f'(teleop && joystick.RightBumper()).WhileTrue({member}.{action});'
    files[Path('src/test/cpp') / f'{cls}Test.cpp'] = f'''{include}
#include "SubsystemTelemetry.hpp"
#include <catch2/catch_test_macros.hpp>

TEST_CASE("{name}: desktop startup", "[generated]") {{
    using Subject = {qualified};
    robot::RegisterSubsystemTelemetry("/{name}");
{setup}
    subject.Periodic();
    CHECK({check});
}}
'''
    return files, (include, declaration, binding)


def insert_after(text, anchor, lines):
    if text.count(anchor) != 1:
        raise SystemExit(f'Expected exactly one wiring anchor: {anchor.strip()}')
    return text.replace(anchor, anchor + lines)


def wire(root, files, wiring):
    header = Path('src/main/include/RobotContainer.hpp')
    source = Path('src/main/cpp/RobotContainer.cpp')
    build = Path('build.gradle')
    original = {}
    for path in (header, source, build):
        if not (root / path).is_file():
            raise SystemExit(f'--wire requires a template checkout: missing {root / path}')
        original[path] = (root / path).read_bytes().decode('utf-8')
    include, member, binding = wiring
    h, cpp, gradle = (text.replace('\r\n', '\n') for text in original.values())
    if include in h or member in h or binding in cpp:
        raise SystemExit('Refusing duplicate RobotContainer wiring')
    h = insert_after(h, '#include "SwerveTelemetry.hpp"\n', include + '\n')
    files[header] = insert_after(h, '    chargerlib::BatterySimManager& batterySim;\n', f'    {member}\n')
    files[source] = insert_after(cpp, '    auto teleop = wpi::cmd::RobotModeTriggers::Teleop();\n',
                                 f'    {binding}\n')
    # Keep the wildcard for existing/manual tests. Gradle unions include patterns.
    target = '        wpilibUserProgramCatch2Test(GoogleTestTestSuiteSpec) {\n'
    if gradle.count(target) != 1:
        raise SystemExit('Missing or ambiguous Catch2 target')
    before, block = gradle.split(target)
    suite, end, after = block.partition('\n        }')
    if not end:
        raise SystemExit('Unterminated Catch2 target')
    tests = [p.name for p in files if p.parent == Path('src/test/cpp')]
    if any(test in suite for test in tests):
        raise SystemExit('Refusing duplicate test registration')
    suite = insert_after(suite, "                    include '**/*.cpp'\n",
                         ''.join(f"                    include '{test}'\n" for test in tests))
    files[build] = before + target + suite + end + after
    return original


def main():
    a = arguments()
    files, wiring = render(a)
    root = a.output_root.resolve()
    for path in files:
        if (root / path).exists() or (ROOT / 'examples/include/subsystems' / path.name).exists():
            raise SystemExit(f'Refusing to overwrite or shadow {path}')
    original = wire(root, files, wiring) if a.wire else {}
    if a.wire and not a.apply:
        for path, text in files.items():
            old = original.get(path, '').replace('\r\n', '\n')
            print(''.join(difflib.unified_diff(old.splitlines(True), text.splitlines(True),
                  f'a/{path.as_posix()}' if old else '/dev/null', f'b/{path.as_posix()}')), end='')
        return
    for path, text in files.items():
        dest = root / path
        if path in original:
            if '\r\n' in original[path]:
                text = text.replace('\n', '\r\n')
            dest.write_bytes(text.encode('utf-8'))
            continue
        dest.parent.mkdir(parents=True, exist_ok=True)
        with dest.open('x', encoding='utf-8') as output:
            output.write(text)
    if not a.wire:
        print(*wiring, sep='\n')


if __name__ == '__main__':
    main()