#!/usr/bin/env python3
"""Build the current sibling portable core with Unreal's compatible Linux SDK.

Prints a plan unless --run is supplied. All output belongs to UnrealFlow,
the authoritative portable source is never modified.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import os
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import sys


PROJECT = Path(__file__).resolve().parents[3]
DEFAULT_ENGINE = Path(os.environ.get('UE_ROOT', Path.home() / 'Applications/UnrealEngine-5.8.3'))
OUTPUT_NAME = 'ue583-linux-x64'
DISABLED_OPTIONS = (
    'BUILD_TESTING', 'FLOW_BUILD_EXAMPLES', 'FLOW_BUILD_CROWD',
    'FLOW_BUILD_BENCHMARKS', 'FLOW_BUILD_TRAFFIC', 'FLOW_BUILD_GUIDANCE',
    'FLOW_BUILD_PREDICTION', 'FLOW_BUILD_CONTINUUM', 'FLOW_BUILD_ECS_HOST',
    'FLOW_ENABLE_TRACY',
)


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def source_hashes(core):
    paths = [core / 'CMakeLists.txt']
    for folder in ('src', 'include', 'cmake'):
        paths.extend(p for p in (core / folder).rglob('*') if p.is_file())
    return {p.relative_to(core).as_posix(): digest(p) for p in sorted(set(paths))}


def cmake_path(path):
    return str(path).replace('\\', '/').replace('"', '\\"')


def run_logged(command, output, name):
    with (output / (name + '.stdout.txt')).open('w') as stdout, \
            (output / (name + '.stderr.txt')).open('w') as stderr:
        completed = subprocess.run(command, cwd=PROJECT, stdout=stdout, stderr=stderr, check=False)
    receipt = {'argv': command, 'returncode': completed.returncode,
               'stdout': name + '.stdout.txt', 'stderr': name + '.stderr.txt'}
    if completed.returncode:
        raise RuntimeError(f'{name} failed ({completed.returncode}), see {output / receipt["stderr"]}')
    return receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--replace', action='store_true',
                        help='Preserve an existing generated build in history before replacing it.')
    parser.add_argument('--core-root', type=Path, default=PROJECT.parent / 'flow-navigation')
    parser.add_argument('--engine-root', type=Path, default=DEFAULT_ENGINE)
    parser.add_argument('--output', type=Path, default=PROJECT / 'Intermediate/FlowNavigationCore' / OUTPUT_NAME)
    parser.add_argument('--jobs', type=int, default=2)
    args = parser.parse_args()
    core = args.core_root.expanduser().resolve()
    engine = args.engine_root.expanduser().resolve()
    output = args.output.expanduser().resolve()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    # Generated files must never land in the authoritative source tree.
    if output == core or core in output.parents:
        parser.error('--output must be outside the portable source tree')
    sdk = engine / 'Engine/Extras/ThirdPartyNotUE/SDKs/HostLinux/Linux_x64/v26_clang-20.1.8-rockylinux8/x86_64-unknown-linux-gnu'
    compiler = sdk / 'bin/clang++'
    bundled_cmake = core / '.tools/cmake-3.31.6/cmake/data/bin/cmake'
    cmake = bundled_cmake if bundled_cmake.is_file() else Path(shutil.which('cmake') or 'cmake')
    toolchain = output / 'unreal-linux-x64.cmake'
    configure = [str(cmake), '-S', str(core), '-B', str(output), '-G', 'Unix Makefiles',
                 '-DCMAKE_TOOLCHAIN_FILE=' + str(toolchain), '-DCMAKE_BUILD_TYPE=Release',
                 '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON', '-DCMAKE_POSITION_INDEPENDENT_CODE=ON',
                 '-DCMAKE_CXX_EXTENSIONS=OFF'] + ['-D' + option + '=OFF' for option in DISABLED_OPTIONS]
    build = [str(cmake), '--build', str(output), '--target', 'flow_navigation', '--parallel', str(args.jobs)]
    plan = {'project_root': str(PROJECT), 'core_root': str(core), 'engine_root': str(engine),
            'output': str(output), 'configure': configure, 'build': build,
            'scope': 'complete current portable flow_navigation target, no Unreal host build'}
    if not args.run:
        print(json.dumps(plan, indent=2))
        return 0
    if output.exists() and not args.replace:
        parser.error('Output already exists. Use --replace to preserve it in history and build a replacement.')
    if output.exists():
        old_manifest = output / 'build_manifest.json'
        if not old_manifest.is_file() or json.loads(old_manifest.read_text()).get('schema') != 'unrealflow-core-build-v1':
            parser.error('Refusing to replace a directory without this tool\'s build manifest, choose a fresh --output.')
    required = (core / 'CMakeLists.txt', core / 'include/flow_navigation/isotropic_field.hpp',
                compiler, sdk / 'bin/llvm-ar', sdk / 'bin/llvm-ranlib',
                sdk / 'include/c++/v1/vector', sdk / 'lib64/libc++.a', sdk / 'lib64/libc++abi.a')
    for path in required:
        if not path.is_file():
            parser.error('Missing required input: ' + str(path))
    version = json.loads((engine / 'Engine/Build/Build.version').read_text())
    if tuple(version[k] for k in ('MajorVersion', 'MinorVersion', 'PatchVersion')) != (5, 8, 3):
        parser.error('This toolchain contract requires Unreal Engine 5.8.3')
    compiler_version = subprocess.run([str(compiler), '--version'], check=True, text=True, capture_output=True).stdout
    if 'clang version 20.1.8' not in compiler_version:
        parser.error('Expected bundled Clang 20.1.8')
    before = source_hashes(core)
    # The archive compiles against these explicit libc++ headers. The consumer
    # links the matching static libraries below, a driver -stdlib flag would be
    # redundant (and warns during compile-only invocations with -nostdinc++).
    flags = ['-nostdinc++', '-isystem', str(sdk / 'include'), '-isystem', str(sdk / 'include/c++/v1'),
             '-fexceptions', '-fno-rtti']
    if output.exists():
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
        history = output.parent / 'history' / (output.name + '-' + stamp)
        history.parent.mkdir(parents=True, exist_ok=True)
        output.rename(history)
        plan['previous_output_preserved'] = str(history)
    output.mkdir(parents=True)
    query = output / '.cmake/api/v1/query'
    query.mkdir(parents=True)
    (query / 'codemodel-v2').touch()
    toolchain.write_text('\n'.join([
        'set(CMAKE_SYSTEM_NAME Linux)', 'set(CMAKE_SYSTEM_PROCESSOR x86_64)',
        f'set(CMAKE_CXX_COMPILER "{cmake_path(compiler)}")',
        'set(CMAKE_CXX_COMPILER_TARGET x86_64-unknown-linux-gnu)',
        f'set(CMAKE_SYSROOT "{cmake_path(sdk)}")',
        f'set(CMAKE_AR "{cmake_path(sdk / "bin/llvm-ar")}")',
        f'set(CMAKE_RANLIB "{cmake_path(sdk / "bin/llvm-ranlib")}")',
        'set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)',
        'set(CMAKE_CXX_FLAGS_INIT "' + shlex.join(flags).replace('"', '\\"') + '")', '',
    ]))
    manifest = {'schema': 'unrealflow-core-build-v1', 'complete': False, **plan,
                'engine_version': version, 'compiler_version': compiler_version.strip(),
                'cmake_version': subprocess.run([str(cmake), '--version'], check=True, text=True, capture_output=True).stdout.strip(),
                'standard_library': 'UE SDK libc++ explicit headers and static consumer libraries',
                'source_sha256': before, 'flags': flags, 'disabled_options': list(DISABLED_OPTIONS),
                'tool_sha256': {str(p): digest(p) for p in (compiler, sdk / 'bin/llvm-ar', sdk / 'bin/llvm-ranlib', cmake)},
                'helper_sha256': digest(Path(__file__)), 'toolchain_sha256': digest(toolchain), 'commands': []}
    try:
        manifest['commands'].append(run_logged(configure, output, 'configure'))
        reply = output / '.cmake/api/v1/reply'
        index = json.loads(next(reply.glob('index-*.json')).read_text())
        model = json.loads((reply / index['reply']['codemodel-v2']['jsonFile']).read_text())
        target_ref = next(t for t in model['configurations'][0]['targets'] if t['name'] == 'flow_navigation')
        target = json.loads((reply / target_ref['jsonFile']).read_text())
        target_sources = sorted(s['path'] for s in target['sources'] if 'compileGroupIndex' in s)
        commands = json.loads((output / 'compile_commands.json').read_text())
        compiled = sorted(Path(c['file']).resolve().relative_to(core).as_posix() for c in commands)
        if target_sources != compiled:
            raise RuntimeError('Target metadata and actual compile commands disagree')
        if not compiled or any(p not in before for p in compiled):
            raise RuntimeError('A compiled target input is missing from the complete current source manifest')
        manifest['target_sources'] = compiled
        manifest['compile_commands_sha256'] = digest(output / 'compile_commands.json')
        manifest['commands'].append(run_logged(build, output, 'build'))
        archive = output / 'libflow_navigation.a'
        manifest['archive'] = {'file': archive.name, 'sha256': digest(archive), 'bytes': archive.stat().st_size}
        consumer_source = Path(__file__).with_name('consumer.cpp')
        consumer = output / 'flow_core_consumer'
        consumer_command = [str(compiler), '--sysroot=' + str(sdk), '-std=c++20', '-O2', '-fPIC', *flags,
                            '-I' + str(core / 'include'), str(consumer_source), str(archive), '-nostdlib++',
                            '-Wl,--start-group', str(sdk / 'lib64/libc++.a'), str(sdk / 'lib64/libc++abi.a'),
                            '-Wl,--end-group', '-lpthread', '-ldl', '-o', str(consumer)]
        manifest['commands'].append(run_logged(consumer_command, output, 'consumer-build'))
        manifest['commands'].append(run_logged([str(consumer)], output, 'consumer-run'))
        manifest['consumer'] = {'source_sha256': digest(consumer_source), 'binary_sha256': digest(consumer)}
        manifest['source_unchanged'] = source_hashes(core) == before
        if not manifest['source_unchanged']:
            raise RuntimeError('Portable source changed during the build')
        manifest['complete'] = True
    except (OSError, RuntimeError, subprocess.SubprocessError, StopIteration, KeyError, ValueError) as error:
        manifest['error'] = str(error)
        manifest['source_unchanged'] = source_hashes(core) == before
        print(str(error), file=sys.stderr)
    finally:
        (output / 'build_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    if manifest['complete']:
        print(json.dumps({'complete': True, 'target_translation_units': len(manifest['target_sources']),
                          'hashed_inputs': len(before), 'archive': str(output / 'libflow_navigation.a'),
                          'consumer_passed': True}, indent=2))
        return 0
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
