"""Build an opt-in overlay for a clean checkout of the pinned S10 SDK."""
import argparse
import hashlib
import os
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REV = 'aebe93a7db39ecfec01af40ba269b8456b733d94'
HASHES = {
    'run_policy/s10_policy_runner.hpp': 'ccf4436a2dc8a6d70a1ad54fc083fc735976addd0088c11d24a034cf253d37e1',
    'CMakeLists.txt': '0fc171684eb093c6ffb26529aa7fc41adfe818a9ff00bcef597907d32a22eae5',
    'policy/policy.onnx': '92db62c118c4ebad3da8bfedb89691f8caae8803966b472b4ce541e1a32f2d0d',
    'S10_description/s10_mjcf/mjcf/S10.xml': '7855e80eb93e55f6bff63dbce195210ee0febf80de6cdfa40baaff6f55f43804'
}
def package(root):
    d = Path(root).expanduser().resolve()
    if (d/'src/S10_sdk_deploy').is_dir():
        d = d/'src/S10_sdk_deploy'
    for rel, digest in HASHES.items():
        if hashlib.sha256((d/rel).read_bytes()).hexdigest() != digest:
            raise SystemExit(f'Unexpected content in {rel}. Use a clean SDK checkout at {REV}.')
    return d

def patched(text):
    changes = [
        ('#include "policy_runner_base.hpp"', '''#include "policy_runner_base.hpp"
#ifdef S10_PRECISION_GAIT
#include "precision_gait.hpp"
#endif'''),
        ('    VecXf kp_, kd_;', '''#ifdef S10_PRECISION_GAIT
    s10precise::Assist assist_;
public:
    int precisionMode() const { return assist_.mode(); }
private:
#endif
    VecXf kp_, kd_;'''),
        ('        run_cnt_ = 0;', '''        run_cnt_ = 0;
#ifdef S10_PRECISION_GAIT
        assist_.reset();
#endif'''),
        ('        current_action_eigen = Onnx_infer(current_observation_);', '''        current_action_eigen = Onnx_infer(current_observation_);
#ifdef S10_PRECISION_GAIT
        const float external[3] = {uc.forward_vel_scale, uc.side_vel_scale, uc.turnning_vel_scale};
#ifdef S10_PRECISION_POLICY_UNITS
        const float* request = command.data();
#else
        const float* request = external;
#endif
        assist_.update(current_observation_.data(), request, run_cnt_, current_action_eigen.data());
#endif'''),
    ]
    for before, after in changes:
        if text.count(before) != 1:
            raise RuntimeError(f'Ambiguous SDK integration point: {before}')
        text = text.replace(before, after)
    return text

CMAKE = '''
option(S10_PRECISION_GAIT "Opt in to the flat-ground low-speed test" OFF)
option(S10_PRECISION_POLICY_UNITS "Use scaled policy commands in the test" OFF)
if(S10_PRECISION_GAIT)
  target_compile_definitions(rl_deploy PRIVATE S10_PRECISION_GAIT=1)
  if(S10_PRECISION_POLICY_UNITS)
    target_compile_definitions(rl_deploy PRIVATE S10_PRECISION_POLICY_UNITS=1)
  endif()
endif()
'''

def stage(sdk, dest):
    dest.mkdir(parents=True, exist_ok=True)
    for h in ('calibration.hpp', 'precision_gait.hpp'):
        shutil.copyfile(ROOT/'include'/h, dest/h)
    (dest/'s10_policy_runner.hpp').write_text(patched((sdk/'run_policy/s10_policy_runner.hpp').read_text()))

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('sdk', type=Path)
    p.add_argument('output', type=Path, help='new workspace path, outside the input SDK')
    args = p.parse_args()
    sdk = package(args.sdk)
    output = args.output.resolve()
    if output.exists() or sdk.parents[1] in output.parents:
        p.error('Use a new, separate output directory')
    for rel in ('interface', 'state_machine', 'third_party/onnxruntime/arm/lib'):
        if not (sdk/rel).is_dir():
            p.error('The workspace export requires the complete S10 package')
    if not (sdk.parent/'drdds').is_dir():
        p.error('The workspace export requires src/drdds')
    output.mkdir(parents=True)
    target = output/'src/S10_sdk_deploy'
    shutil.copytree(sdk, target, symlinks=True)
    shutil.copytree(sdk.parent/'drdds', output/'src/drdds', symlinks=True)
    shutil.copyfile(sdk.parents[1]/'LICENSE', output/'LICENSE.upstream')
    shutil.copyfile(ROOT/'LICENSE', output/'LICENSE.precision')
    stage(sdk, target/'run_policy')
    with (target/'CMakeLists.txt').open('a') as f:
        f.write(CMAKE)
    print(f'Exported {output}. S10_PRECISION_GAIT defaults to OFF.')
if __name__ == '__main__':
    main()
