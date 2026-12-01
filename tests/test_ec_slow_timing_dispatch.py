#!/usr/bin/env python3
"""Verify slow timing publication skips clean slaves without changing ordering."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/ethercat'
source = (root / 'ecmcEc.cpp').read_text()
header = (root / 'ecmcEcSlave.h').read_text()
getter = next(line.strip() for line in header.splitlines()
              if 'bool hasDirtyTimingAsyn() const' in line)
start = source.index('void ecmcEc::slowExecute() {')
dispatch = source[start:source.index('\n}', start) + 2]
program = r'''
#include <cassert>
#include <vector>
#define ECMC_RT_LOG_ETHERCAT_DEBUG(...) ((void)0)
std::vector<int> trace;
struct Slave {
  bool timingAsynDirty_ = false;
  int id = 0;
''' + getter + r'''
  void refreshTimingAsyn() {
    assert(timingAsynDirty_);
    trace.push_back(id);
    timingAsynDirty_ = false;
  }
};
struct Domain {
  void slowExecute() { trace.push_back(99); }
};
struct ecmcEc {
  Slave slaves[3];
  Slave *slaveArray_[4] = {&slaves[0], nullptr, &slaves[1], &slaves[2]};
  int slaveCounter_ = 4;
  Domain domain;
  Domain *domains_[1] = {&domain};
  int domainCounter_ = 1;
  void slowExecute();
};
''' + dispatch + r'''
int main() {
  ecmcEc ec;
  for (int i = 0; i < 3; ++i) ec.slaves[i].id = i;
  ec.slowExecute();
  assert((trace == std::vector<int>{99}));
  trace.clear();
  ec.slaves[0].timingAsynDirty_ = true;
  ec.slaves[2].timingAsynDirty_ = true;
  ec.slowExecute();
  assert((trace == std::vector<int>{99,0,2}));
  trace.clear();
  ec.slowExecute();
  assert((trace == std::vector<int>{99}));
  trace.clear();
  ec.slaves[1].timingAsynDirty_ = true;
  ec.slowExecute();
  assert((trace == std::vector<int>{99,1}));
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'dispatch.cpp'
    exe = Path(directory) / 'dispatch'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('Slow timing dispatch: domain reset order and dirty publication preserved.')
