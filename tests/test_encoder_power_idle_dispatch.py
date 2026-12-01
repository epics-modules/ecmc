#!/usr/bin/env python3
"""Check idle power dispatch and unconditional completion tracking."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / 'devEcmcSup/motion/ecmcAxisBase.cpp').read_text()
start = source.index('  // Track completion even when power control')
end = source.index('  if (encoderPowerEnablePending_)', start)
dispatch = source[start:end]
program = r'''
#include <cassert>
struct Word { bool localBusy, enable, enabled; };
struct Status { Word statusWord_; };
struct Axis {
  struct { Status status_, statusOld_; int powerEnabledEncoderCount_; } data_;
  bool encoderPowerMoveCompleted_;
  int encoderPowerBackupIndex_;
  int calls = 0;
  void encoderPowerIdleSM() { ++calls; }
  void tick() {
    auto &statusWord = data_.status_.statusWord_;
''' + dispatch + r'''
  }
};
int main() {
  // Compare every relevant Boolean combination to the former implementation.
  for (int bits = 0; bits < 128; ++bits) {
    Axis a{};
    a.data_.statusOld_.statusWord_.localBusy = bits & 1;
    a.data_.status_.statusWord_.localBusy = bits & 2;
    a.data_.status_.statusWord_.enable = bits & 4;
    a.data_.status_.statusWord_.enabled = bits & 8;
    a.data_.powerEnabledEncoderCount_ = (bits & 16) ? 1 : 0;
    a.encoderPowerBackupIndex_ = (bits & 32) ? 0 : -1;
    a.encoderPowerMoveCompleted_ = bits & 64;
    bool completed = a.encoderPowerMoveCompleted_;
    const auto &word = a.data_.status_.statusWord_;
    if (a.data_.statusOld_.statusWord_.localBusy && !word.localBusy)
      completed = true;
    if (!word.enable && !word.enabled && a.encoderPowerBackupIndex_ < 0)
      completed = false;
    a.tick();
    assert(a.encoderPowerMoveCompleted_ == completed);
    assert(a.calls == (a.data_.powerEnabledEncoderCount_ ||
                       a.encoderPowerBackupIndex_ >= 0));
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
print('Encoder power idle: completion tracking and optional dispatch passed.')
