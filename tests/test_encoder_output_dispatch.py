#!/usr/bin/env python3
"""Check the production encoder output guard against the legacy conditions."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/motion'
header = (root / 'ecmcEncoder.h').read_text()
axis = (root / 'ecmcAxisBase.cpp').read_text()
start = header.index('  bool needsRtOutputUpdate() const {')
getter = header[start:header.index('\n  }', start) + 4]
start = axis.index('  // Write encoder entries')
end = axis.index('\n\n', start)
dispatch = axis[start:end]
program = r'''
#include <cassert>
struct Encoder {
  bool domainOK_ = true, powerEnabled_ = false, hwResetDefined_ = false;
  bool encLatchFunctEnabled_ = false, encLatchControlEnabled_ = false;
  bool touchProbeFunctEnabled_ = false, touchProbeControlEnabled_ = false;
  int calls = 0;
''' + getter + r'''
  void writeEntries() { ++calls; }
};
struct Axis {
  struct { int encoderCount = 1; } status;
  Encoder encoder;
  Encoder *encArray_[1] = {&encoder};
  void tick() {
''' + dispatch + r'''
  }
};
int main() {
  Axis a;
  auto &e = a.encoder;
  for (unsigned mask = 0; mask < 128; ++mask) {
    e.domainOK_ = mask & 1;
    e.powerEnabled_ = mask & 2;
    e.hwResetDefined_ = mask & 4;
    e.encLatchFunctEnabled_ = mask & 8;
    e.encLatchControlEnabled_ = mask & 16;
    e.touchProbeFunctEnabled_ = mask & 32;
    e.touchProbeControlEnabled_ = mask & 64;
    bool expected = e.domainOK_ && (e.powerEnabled_ ||
        (e.encLatchFunctEnabled_ && e.encLatchControlEnabled_) ||
        (e.touchProbeFunctEnabled_ && e.touchProbeControlEnabled_) ||
        e.hwResetDefined_);
    int before = e.calls;
    a.tick();
    assert(e.calls == before + expected);
  }
  // A pending disable keeps control enabled until the final idle write.
  e.domainOK_ = true;
  e.powerEnabled_ = e.hwResetDefined_ = false;
  e.encLatchFunctEnabled_ = e.encLatchControlEnabled_ = true;
  e.touchProbeFunctEnabled_ = e.touchProbeControlEnabled_ = false;
  int before = e.calls;
  a.tick();
  assert(e.calls == before + 1);
  e.encLatchControlEnabled_ = false;
  a.tick();
  assert(e.calls == before + 1);
  // A defined reset is still written each valid cycle, including zero.
  e.hwResetDefined_ = true;
  a.tick();
  a.tick();
  assert(e.calls == before + 3);
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'dispatch.cpp'
    exe = Path(directory) / 'dispatch'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('Encoder output dispatch: all 128 conditions, final idle and reset writes passed.')
