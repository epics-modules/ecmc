#!/usr/bin/env python3
"""Check the production position-compare dispatch and publication guard."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/motion'
axis = (root / 'ecmcAxisBase.cpp').read_text()
header = (root / 'ecmcPositionCompare.h').read_text()
compare = (root / 'ecmcPositionCompare.cpp').read_text()
getter = next(line.strip() for line in header.splitlines()
              if 'bool hasAsynParams() const' in line)
begin = axis.index('  if (positionCompare_.hasAsynParams()) {')
end = axis.index('  }', begin) + len('  }')
dispatch = axis[begin:end]
assert 'if (!asynParamsCreated_)' in compare.split(
    'void ecmcPositionCompare::refreshAsyn(bool force) {', 1)[1]
program = r'''
#include <cassert>
struct Compare {
  bool asynParamsCreated_ = false;
  bool active = false;
  int calls = 0;
''' + getter + r'''
  void refreshAsyn(bool force) { assert(!force); ++calls; }
};
void tick(Compare &positionCompare_) {
''' + dispatch + r'''
}
int main() {
  Compare compare;
  tick(compare);
  assert(compare.calls == 0);
  compare.active = true;
  tick(compare);
  assert(compare.calls == 0);
  compare.asynParamsCreated_ = true;
  tick(compare);
  assert(compare.calls == 1);
  compare.active = false;
  tick(compare);
  assert(compare.calls == 2);
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'dispatch.cpp'
    exe = Path(directory) / 'dispatch'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('Position compare: unconfigured dispatch skipped; active and inactive configured publication preserved.')
