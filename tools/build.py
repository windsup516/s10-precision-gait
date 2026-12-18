"""Compile the actual SDK policy runner as three offline shared libraries."""
from pathlib import Path
import os
import platform
import shutil
import subprocess
import sys
from overlay import ROOT, package, stage
import onnxruntime as ort

def build(sdk, build_dir, variants=('stock','assist','scaled')):
    build_dir.mkdir(exist_ok=True, parents=True)
    apple = sys.platform == 'darwin'
    arch = 'arm' if platform.machine().lower() in ('aarch64', 'arm64') else 'x86'
    libdir = Path(ort.__file__).resolve().parent/'capi'
    libs = sorted(libdir.glob('libonnxruntime.*.dylib' if apple else 'libonnxruntime.so.*'))
    if not libs:
        raise RuntimeError(f'Install the pinned onnxruntime wheel, missing library in {libdir}')
    types = sdk/'include/types'
    if apple:
        # The vendor's common_types.h includes two unused Linux headers.
        # Limit this portability change to a copy internal to this test.
        types = build_dir/'types'
        types.mkdir(exist_ok=True)
        body = (sdk/'include/types/common_types.h').read_text()
        for header in ['sys/epoll.h','sys/timerfd.h']:
            body = body.replace(f'#include <{header}>','')
        (types/'common_types.h').write_text(body)
        shutil.copyfile(sdk/'include/types/custom_types.h', types/'custom_types.h')
    patched = build_dir/'run_policy'
    stage(sdk, patched)
    stock = sdk/'run_policy'
    if apple:
        # The Linux utility function passes CLOCK_MONOTONIC as literal 1.
        # Darwin requires the named clockid_t. No timing enters the policy.
        stock = build_dir/'stock'
        stock.mkdir(exist_ok=True)
        for src in [sdk/'run_policy/s10_policy_runner.hpp',patched/'s10_policy_runner.hpp']:
            dest = (stock if src.parent!=patched else patched)/src.name
            dest.write_text(src.read_text().replace('clock_gettime(1,', 'clock_gettime(CLOCK_MONOTONIC,'))
    common = [os.environ.get('CXX', 'c++'), '-std=c++17', '-O2', '-DNDEBUG', '-fPIC',
              '-dynamiclib' if apple else '-shared', '-pthread']
    inc = [stock, sdk/'run_policy',types,sdk/'include/utils',sdk/'third_party/eigen',
           sdk/f'third_party/onnxruntime/{arch}/include']
    for name in variants:
        args = list(common)
        if name != 'stock':
            args.extend(['-DS10_PRECISION_GAIT=1','-I'+str(patched)])
        if name == 'scaled':
            args.append('-DS10_PRECISION_POLICY_UNITS=1')
        args += ['-I'+str(p) for p in inc]
        args += [str(ROOT/'eval/bridge.cpp'),str(libs[-1]),'-Wl,-rpath,'+str(libdir),
                 '-o',str(build_dir/(name+'.so'))]
        print('Building', name, 'with', libs[-1].name, flush=True)
        subprocess.run(args, check=True)

if __name__=='__main__':
    build(package(sys.argv[1]), ROOT/'build', tuple(sys.argv[2:]) or ('stock','assist','scaled'))
