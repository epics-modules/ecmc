#!/usr/bin/env python3
"""Exercise all production RT refresh overloads and the live port gate."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/com'
header = (root / 'ecmcAsynPortDriver.h').read_text()
source = (root / 'ecmcAsynDataItem.cpp').read_text()
getter = next(line.strip() for line in header.splitlines()
              if 'rtThreadComAllowed() const' in line)
start = source.index('int ecmcAsynDataItem::refreshParamRT(int force)')
end = source.index('void ecmcAsynDataItem::refresh()', start)
production = source[start:end]
program = r'''
#include <cassert>
#include <cstddef>
#include <cstdint>
enum { ERROR_ASYN_NOT_REFRESHED_RETURN = -1 };
struct Port {
  bool allowRtThreadCom_ = false;
''' + getter + r'''
};
struct ecmcAsynDataItem {
  Port *asynPortDriver_;
  struct { uint8_t *data; size_t dataSize; } dataItem_;
  struct { int initialized = 0; } paramInfo_;
  bool subscribers = false;
  bool hasDataUpdatedCallbacks() const { return subscribers; }
  int refreshMigratedArrayRT(uint8_t *, size_t);
  int calls = 0, lastForce = 0;
  size_t lastBytes = 0;
  uint8_t *lastData = nullptr;
  int refreshParamRT(int);
  int refreshParamRT(int, size_t);
  int refreshParamRT(int, uint8_t *, size_t);
  int refreshParam(int);
  int refreshParam(int, size_t);
  int refreshParam(int force, uint8_t *data, size_t bytes) {
    ++calls;
    lastForce = force;
    lastData = data;
    lastBytes = bytes;
    return 7;
  }
};
''' + production + r'''
int main() {
  Port port;
  uint8_t data[8] = {}, other[4] = {};
  ecmcAsynDataItem item{};
  item.asynPortDriver_ = &port;
  item.dataItem_ = {data, sizeof(data)};
  for (bool allow : {false, true, false, true}) {
    port.allowRtThreadCom_ = allow;
    int oldCalls = item.calls;
    int expected = allow ? 7 : ERROR_ASYN_NOT_REFRESHED_RETURN;
    assert(item.refreshParamRT(0) == expected);
    if (allow) assert(item.lastData == data && item.lastBytes == 8 && item.lastForce == 0);
    assert(item.refreshParamRT(1, 3) == expected);
    if (allow) assert(item.lastData == data && item.lastBytes == 3 && item.lastForce == 1);
    assert(item.refreshParamRT(1, other, 4) == expected);
    if (allow) assert(item.lastData == other && item.lastBytes == 4 && item.lastForce == 1);
    assert(item.calls == oldCalls + (allow ? 3 : 0));
  }
  for (bool linked : {false, true}) {
    for (bool subscribed : {false, true}) {
      item.paramInfo_.initialized = linked;
      item.subscribers = subscribed;
      port.allowRtThreadCom_ = false;
      int before = item.calls;
      auto *previous = item.dataItem_.data;
      assert(item.refreshMigratedArrayRT(other, 4) == ERROR_ASYN_NOT_REFRESHED_RETURN);
      assert(item.calls == before && item.dataItem_.data == previous);
      port.allowRtThreadCom_ = true;
      assert(item.refreshMigratedArrayRT(other, 4) == (linked || subscribed ? 7 : 0));
      assert(item.calls == before + (linked || subscribed ? 1 : 0));
      if (linked || subscribed) {
        assert(item.lastForce == 1 && item.lastData == other && item.lastBytes == 4);
      } else {
        assert(item.dataItem_.data == other && item.dataItem_.dataSize == 4);
      }
    }
  }
  port.allowRtThreadCom_ = false;
  assert(item.refreshParam(1) == 7);
  assert(item.refreshParam(0, 2) == 7);
}
'''
program = '#include <initializer_list>\n' + program
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'gate.cpp'
    exe = Path(directory) / 'gate'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('Asyn RT gate: all overloads, live transitions, forced refresh and non-RT bypass passed.')
