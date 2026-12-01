#!/usr/bin/env python3
"""A/B benchmark of production motion code, using ten offline virtual axes.

Run on the same machine, compiler and CPU affinity for both revisions.
No IOC, EtherCAT master, real asyn callbacks or RT scheduler is created.
Results are motion-side CPU time per ten-axis cycle, NOT whole IOC time.
"""
import argparse
import io
import json
import os
from pathlib import Path
import statistics
import subprocess
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--baseline', default='fd12af5eacf26bd0571674bbf908ad539adb5ea3')
parser.add_argument('--candidate', default='HEAD')
parser.add_argument('--runs', type=int, default=7)
args = parser.parse_args()
if args.runs < 3:
    parser.error('at least three runs required')

MAIN = r'''
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <cstdint>
#include <vector>
int main(int argc, char **argv) {
  const bool moving = argc > 1 && std::atoi(argv[1]);
  std::vector<std::unique_ptr<Rig>> axes;
  for (int i=0;i<10;++i) {
    auto r=std::make_unique<Rig>(true,false,i%2==0,false,false);
    CHECK(r->axis->getPrimEnc()->setPowerEnable(false)==0);
    CHECK(r->axis->setEnableAutoEnable(false)==0);
    CHECK(r->axis->setRealTimeStarted(true)==0);
    r->ready=1; r->alarm=0;
    for(int j=0;j<2500;++j) r->axis->execute(true);
    CHECK(!r->axis->getInStartupPhase());
    CHECK(!r->axis->getErrorID());
    CHECK(r->axis->setEnable(true)==0);
    for(int j=0;j<100;++j) r->axis->execute(true);
    CHECK(r->axis->getEnabled());
    if(moving && i<5) CHECK(r->axis->moveVelocity(.2,1,1)==0);
    axes.push_back(std::move(r));
  }
  // Untimed deterministic cycle-by-cycle trace, separate from benchmark.
  if (argc>2 && std::atoi(argv[2])) {
    std::cout<<std::setprecision(17);
    for(int cycle=0;cycle<5000;++cycle) {
      for(size_t i=0;i<axes.size();++i) {
        auto &r=*axes[i];
        if(cycle==500 && i==0) r.axis->stopMotion(0);
        if(cycle==1000 && i==1) r.axis->stopMotion(1);
        if(cycle==1500 && i==1) r.axis->setEnable(true);
        if(cycle==2000 && i==2) r.axis->moveAbsolutePosition(10.3,.2,1,1);
        if(cycle==3000 && i==3) r.axis->moveVelocity(-.1,1,1);
        if(cycle==4000 && i==3) r.axis->stopMotion(0);
        r.physical+=r.axis->getAxisStatusDataPtr()->currentVelocitySetpoint*.001;
        r.raw=static_cast<uint32_t>(std::llround(r.physical*1000));
        r.axis->execute(true);
        const auto *v=r.axis->getAxisStatusDataPtr();
        std::cout<<"TRACE "<<cycle<<" "<<i<<" "<<v->currentPositionActual<<" "
          <<v->currentPositionSetpoint<<" "<<v->currentVelocityActual<<" "
          <<v->currentVelocitySetpoint<<" "<<r.axis->getEnable()<<" "
          <<r.axis->getEnabled()<<" "<<r.axis->getBusy()<<" "<<r.axis->getExecute()
          <<" "<<r.axis->getErrorID()<<" "<<r.axis->getMon()->getAtTarget()<<"\n";
      }
    }
    return 0;
  }
  constexpr int batches=100, cycles=1000;
  double checksum=0;
  std::vector<double> samples;
  samples.reserve(batches);
  for(int b=0;b<batches;++b) {
    const auto start=std::chrono::steady_clock::now();
    for(int cycle=0;cycle<cycles;++cycle) {
      for(size_t i=0;i<axes.size();++i) {
        auto &r=*axes[i];
        if(moving && i<5) {
          r.physical += r.axis->getAxisStatusDataPtr()->currentVelocitySetpoint*.001;
          r.raw=static_cast<uint32_t>(std::llround(r.physical*1000));
        }
        r.axis->execute(true);
      }
    }
    const auto stop=std::chrono::steady_clock::now();
    samples.push_back(std::chrono::duration<double,std::nano>(stop-start).count()/cycles);
  }
  for(auto &r:axes) {
    CHECK(!r->axis->getErrorID());
    checksum+=r->axis->getPrimEnc()->getActPos();
  }
  std::cout<<std::setprecision(17)<<checksum;
  for(double v:samples) std::cout<<" "<<v;
  std::cout<<"\n";
}
'''
def checkout(revision, target):
    sha = subprocess.check_output(['git','-C',str(ROOT),'rev-parse',revision],text=True).strip()
    archive = subprocess.check_output(['git','-C',str(ROOT),'archive',sha])
    target.mkdir()
    with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
        tar.extractall(target, filter='data')
    return sha

def build(tree, work):
    work.mkdir()
    sup=tree/'devEcmcSup'
    prefix=(tree/'tests/encoder-power/encoder_power_checks.cpp').read_text().split('int main() {',1)[0]
    (work/'bench.cpp').write_text(prefix+MAIN)
    sources=[tree/'tools/plc-test/offline/motion_support.cpp',sup/'main/ecmcError.cpp']
    sources += [sup/'com'/f'{n}.cpp' for n in ('ecmcDataLink','ecmcDataAccess','ecmcDataItem')]
    sources += [sup/'motion'/f'{n}.cpp' for n in (
        'ecmcAxisBase','ecmcAxisVirt','ecmcAxisData','ecmcAxisSequencer','ecmcEncoder',
        'ecmcMonitor','ecmcTrajectoryBase','ecmcTrajectoryTrapetz','ecmcFilter',
        'ecmcMotionUtils','ecmcPositionCompare','ecmcPIDController','ecmcAxisPVTSequence')]
    includes=[tree/'tools/plc-test/offline']+[sup/n for n in ('motion','main','misc','com','ethercat','sequence')]
    quote=lambda paths:' '.join('"'+str(p)+'"' for p in paths)
    (work/'CMakeLists.txt').write_text(
        'cmake_minimum_required(VERSION 3.16)\nproject(TypicalMotionBench LANGUAGES CXX)\n'
        'set(CMAKE_CXX_STANDARD 17)\ninclude_directories('+quote(includes)+')\n'
        'add_executable(bench bench.cpp '+quote(sources)+')\n')
    subprocess.run(['cmake','-S',str(work),'-B',str(work/'build'),
                    '-DCMAKE_BUILD_TYPE=Release',
                    '-DCMAKE_CXX_COMPILER='+os.environ.get('CXX','g++')],check=True,stdout=subprocess.DEVNULL)
    subprocess.run(['cmake','--build',str(work/'build'),'--parallel','2'],check=True,stdout=subprocess.DEVNULL)
    return work/'build/bench'

with tempfile.TemporaryDirectory(prefix='ecmc-typical-motion-bench-') as directory:
    work=Path(directory)
    revisions={}
    binaries={}
    for name,revision in [('before',args.baseline),('after',args.candidate)]:
        revisions[name]=checkout(revision,work/(name+'-source'))
        binaries[name]=build(work/(name+'-source'),work/(name+'-build'))
    result={'revisions':revisions,'axes':10,'sample_period_us':1000,
            'scope':'offline virtual motion axes only; no real EtherCAT/asyn transport'}
    for moving in (0,1):
        traces={}
        for mode in ('before','after'):
            output=subprocess.check_output([str(binaries[mode]),str(moving),'1'],text=True)
            traces[mode]=[line for line in output.splitlines() if line.startswith('TRACE ')]
            if len(traces[mode])!=50000:
                raise RuntimeError('Incomplete axis execution trace')
        for index,(before,after) in enumerate(zip(traces['before'],traces['after'])):
            if before!=after:
                raise RuntimeError(f'Axis trace mismatch at {index}: {before} != {after}')
        result['moving_trace' if moving else 'idle_trace']={'matched_axis_cycles':50000}
        samples={'before':[],'after':[]}
        checksums={}
        paired=[]
        for run in range(args.runs):
            pair={}
            for mode in (('before','after') if run%2==0 else ('after','before')):
                values=list(map(float,subprocess.check_output(
                    [str(binaries[mode]),str(moving)],text=True).strip().splitlines()[-1].split()))
                checksum=values[0]
                if mode in checksums and checksums[mode]!=checksum:
                    raise RuntimeError('Non-reproducible final position')
                checksums[mode]=checksum
                samples[mode].append(statistics.median(values[1:])/1000)
                pair[mode]=samples[mode][-1]
            paired.append(pair['before']-pair['after'])
        if abs(checksums['before']-checksums['after'])>1e-9:
            raise RuntimeError('Final encoder positions differ')
        med={k:statistics.median(v) for k,v in samples.items()}
        result['five_moving_five_idle' if moving else 'ten_enabled_idle']={
            'median_us_per_cycle':med,'paired_savings_us':statistics.median(paired),
            'motion_reduction_percent':100*(1-med['after']/med['before']),
            'run_medians_us':samples,'final_position_checksum':checksums}
    print(json.dumps(result,indent=2))
