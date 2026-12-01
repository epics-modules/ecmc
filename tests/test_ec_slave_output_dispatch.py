#!/usr/bin/env python3
"""Check production EtherCAT output dispatch with sparse/live membership."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/ethercat'
source = (root / 'ecmcEc.cpp').read_text()
header = (root / 'ecmcEcSlave.h').read_text()
getter = next(line.strip() for line in header.splitlines()
              if 'bool hasRtOutputEntries() const' in line)
start = source.index('int ecmcEc::updateOutProcessImage() {')
end = source.index('  // I/O intr', start)
dispatch = source[start:end]
program = r'''
#include <cassert>
#include <vector>
std::vector<int> trace;
struct Slave {
  unsigned entryCounterRtOutput_ = 0;
  int id = 0;
''' + getter + r'''
  void updateOutProcessImage() { trace.push_back(id); }
};
struct Map {
  void updateOutProcessImage() { trace.push_back(99); }
};
struct ecmcEc {
  int slaveCounter_ = 4;
  Slave slaves[4];
  Slave *slaveArray_[4] = {&slaves[0], &slaves[1], &slaves[2], &slaves[3]};
  int ecMemMapRtOutputCounter_ = 1;
  Map map;
  Map *ecMemMapRtOutput_[1] = {&map};
  int updateOutProcessImage();
};
''' + dispatch + r'''
  return 0;
}
int main() {
  ecmcEc ec;
  for (int i = 0; i < 4; ++i) ec.slaves[i].id = i;
  ec.updateOutProcessImage();
  assert((trace == std::vector<int>{99}));
  trace.clear();
  ec.slaves[1].entryCounterRtOutput_ = 2;
  ec.slaves[3].entryCounterRtOutput_ = 1;
  ec.updateOutProcessImage();
  assert((trace == std::vector<int>{1,3,99}));
  trace.clear();
  ec.slaves[1].entryCounterRtOutput_ = 0;
  ec.slaves[0].entryCounterRtOutput_ = 1;
  ec.updateOutProcessImage();
  assert((trace == std::vector<int>{0,3,99}));
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'dispatch.cpp'
    exe = Path(directory) / 'dispatch'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('EtherCAT output dispatch: sparse membership, live changes and memmap order passed.')
