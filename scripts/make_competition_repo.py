#!/usr/bin/env python3
"""Export this checkout as a standalone competition tree, including ChargerLib sources."""
import argparse
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SKIP = {'.git', '.gradle', 'build', '__pycache__', '.cache', 'ctre_sim', 'logs'}
TEMPLATE = {
    '.gitmodules', 'examples', 'src/test/cpp/ExamplesTest.cpp',
    'scripts/new_subsystem.py', 'scripts/test_new_subsystem.py',
    'scripts/make_competition_repo.py', 'scripts/new_project.ps1',
    'tools/subsystem-generator.html', 'networktables.json', 'simgui.json',
    'simgui-window.json', 'simgui-ds.json', 'compile_commands.json',
    '.github/workflows/docs.yml', 'docs/.vitepress', 'docs/package.json',
    'docs/package-lock.json', 'docs/index.md', 'docs/start-here.md',
    'docs/MECHANISMS.md', 'docs/public', 'docs/node_modules',
}


def ignore(directory, names):
    folder = Path(directory).relative_to(ROOT)
    return [name for name in names if name in SKIP or name.endswith(('.wpilog', '.log'))
            or (folder / name).as_posix() in TEMPLATE]


def competition_build():
    text = (ROOT / 'build.gradle').read_bytes().decode('utf-8')
    target = '        wpilibUserProgramCatch2Test(GoogleTestTestSuiteSpec) {'
    if text.count(target) != 1:
        raise ValueError('Expected one Catch2 target')
    before, suite = text.split(target)
    suite, end, after = suite.partition('\n        }')
    if not end:
        raise ValueError('Unterminated Catch2 target')
    entries = r'''srcDir[ \t]+['"]examples/(?:include|cpp)['"]'''
    comment = r'// All .* starters.*test-only\.'
    suite = re.sub(rf'(?m)^[ \t]*(?:{entries}|{comment})[ \t]*\r?\n', '', suite)
    if 'examples/' in suite:
        raise ValueError('Unexpected example references in Catch2 target')
    return (before + target + suite + end + after).encode('utf-8')


def export(args):
    dest = args.dest.expanduser().absolute()
    if dest.is_symlink() or getattr(dest, 'is_junction', lambda: False)():
        raise ValueError('Destination must not be a link')
    dest = dest.resolve()
    if dest == ROOT or dest in ROOT.parents or ROOT in dest.parents or dest == Path.home():
        raise ValueError('Choose a separate destination outside the template')
    if dest.exists() and (not dest.is_dir() or (any(dest.iterdir()) and not args.force)):
        raise ValueError('Expected an empty destination directory (or use --force)')
    if not (ROOT / 'ChargerLib/include/chargerlib').is_dir():
        raise ValueError('Initialize the ChargerLib submodule before copying')
    build = competition_build()
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        stage = Path(tmp) / 'project'
        shutil.copytree(ROOT, stage, ignore=ignore, symlinks=True)
        # Replace rather than follow a copied symlink back into the source tree.
        (stage / 'build.gradle').unlink()
        (stage / 'build.gradle').write_bytes(build)
        # Keep the guide table useful after removing template-only pages.
        readme = stage / 'README.md'
        if readme.is_file() and not readme.is_symlink():
            text = readme.read_text(encoding='utf-8')
            for page in ('examples/START_HERE.md', 'docs/MECHANISMS.md'):
                text = text.replace(f']({page})',
                                    f'](https://github.com/team7174/2027-TEMPLATE/blob/main/{page})')
            readme.write_text(text, encoding='utf-8')
        if args.init_git or args.remote:
            subprocess.run(['git', 'init'], cwd=stage, check=True)
        if args.remote:
            subprocess.run(['git', 'remote', 'add', '--', 'origin', args.remote], cwd=stage, check=True)
        if dest.exists():
            dest.rename(Path(tmp) / 'previous')
        try:
            stage.rename(dest)
        except OSError:
            if (Path(tmp) / 'previous').exists():
                (Path(tmp) / 'previous').rename(dest)
            raise
    print(f'Created {dest}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dest', required=True, type=Path)
    parser.add_argument('--force', action='store_true', help='replace the entire destination')
    parser.add_argument('--init-git', action='store_true', help='initialize a fresh repository')
    parser.add_argument('--remote', help='set origin (implies --init-git)')
    try:
        export(parser.parse_args())
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()