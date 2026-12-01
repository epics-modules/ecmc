#!/usr/bin/env python3
"""Verify motor-record command snapshots and synchronous publication."""
from pathlib import Path
import os
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] /
          'devEcmcSup/motion/ecmcAxisBase.cpp').read_text()
start = source.index('  if(memcmp(&mrCmdsOld_,&mrCmds_')
end = source.index('  // Update status entry if linked', start)
dispatch = source[start:end]
program = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
enum { ECMC_ASYN_AX_MR_CMD_ID = 0 };
struct Axis {
  uint32_t mrCmdsOld_ = 0, mrCmds_ = 0;
  int copies = 0, publications = 0;
  struct Param {
    Axis *axis;
    void refreshParamRT(int force) {
      assert(force == 1);
      ++axis->publications;
      assert(axis->mrCmdsOld_ != axis->mrCmds_);
    }
  } param{this};
  struct { Param *axAsynParams_[1]; } data_{{&param}};
  void *copy(void *dst, const void *src, size_t size) {
    ++copies;
    return std::memcpy(dst, src, size);
  }
  void tick() {
''' + dispatch.replace('memcpy(', 'copy(') + r'''
  }
};
int main() {
  Axis a;
  for (unsigned cycle = 0; cycle < 1000; ++cycle) {
    if (cycle % 17 == 0) a.mrCmds_ ^= 3;
    bool changed = a.mrCmdsOld_ != a.mrCmds_;
    int before = a.publications, copies = a.copies;
    a.tick();
    assert(a.mrCmdsOld_ == a.mrCmds_);
    assert(a.publications == before + changed);
    assert(a.copies == copies + changed);
  }
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'dispatch.cpp'
    exe = Path(directory) / 'dispatch'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('Motor-record snapshots: unchanged writes skipped, synchronous publication preserved.')
