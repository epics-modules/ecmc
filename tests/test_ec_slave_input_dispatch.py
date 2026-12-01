#!/usr/bin/env python3
"""Check production input dispatch, including mailbox-only and timing-only slaves."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/ethercat'
source = (root / 'ecmcEc.cpp').read_text()
header = (root / 'ecmcEcSlave.h').read_text()
start = header.index('  bool needsRtInputUpdate() const {')
getter = header[start:header.index('\n  }', start) + 4]
start = source.index('int ecmcEc::updateInputProcessImage() {')
dispatch = source[start:source.index('\n}', start) + 2]
program = r'''
#include <atomic>
#include <cassert>
#include <vector>
std::vector<int> trace;
struct Slave {
  unsigned entryCounterRtInput_ = 0;
  int asyncSDOCounter_ = 0, id = 0;
  std::atomic<bool> timingStartupReady_{true};
  bool lastTimingAllowed = false;
''' + getter + r'''
  void updateInputProcessImage(bool allowed) {
    trace.push_back(id);
    lastTimingAllowed = allowed;
  }
};
struct Map {
  void updateInputProcessImage() { trace.push_back(99); }
};
struct ecmcEc {
  int slaveCounter_ = 4;
  Slave slaves[4];
  Slave *slaveArray_[4] = {&slaves[0], &slaves[1], &slaves[2], &slaves[3]};
  int ecMemMapRtInputCounter_ = 1;
  Map map;
  Map *ecMemMapRtInput_[1] = {&map};
  std::atomic<bool> timingReadsReleased_{false};
  int updateInputProcessImage();
};
''' + dispatch + r'''
int main() {
  ecmcEc ec;
  for (int i = 0; i < 4; ++i) ec.slaves[i].id = i;
  ec.slaves[0].entryCounterRtInput_ = 1;
  ec.slaves[1].asyncSDOCounter_ = 1;
  ec.slaves[2].timingStartupReady_ = false;
  ec.updateInputProcessImage();
  assert((trace == std::vector<int>{0,1,2,99}));
  assert(!ec.slaves[2].lastTimingAllowed);
  trace.clear();
  ec.timingReadsReleased_ = true;
  ec.updateInputProcessImage();
  assert((trace == std::vector<int>{0,1,2,99}));
  assert(ec.slaves[2].lastTimingAllowed);
  trace.clear();
  ec.slaves[2].timingStartupReady_ = true;
  ec.updateInputProcessImage();
  assert((trace == std::vector<int>{0,1,99}));
  trace.clear();
  // Rediscovery and configuration changes are observed without a cache.
  ec.slaves[0].entryCounterRtInput_ = 0;
  ec.slaves[2].timingStartupReady_ = false;
  ec.slaves[3].entryCounterRtInput_ = 1;
  ec.updateInputProcessImage();
  assert((trace == std::vector<int>{1,2,3,99}));
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'dispatch.cpp'
    exe = Path(directory) / 'dispatch'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('EtherCAT input dispatch: PDO, mailbox, discovery, rediscovery and memmap order passed.')
