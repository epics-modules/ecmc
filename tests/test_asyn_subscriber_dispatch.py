#!/usr/bin/env python3
"""Check the production asyn subscriber fast path."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/com'
def method(path, signature):
    source = (root / path).read_text()
    start = source.index(signature)
    return source[start:source.index('\n}', start) + 2]

refresh = method('ecmcAsynDataItem.cpp', 'void ecmcAsynDataItem::refresh()')
base = method('ecmcDataItem.cpp', 'void ecmcDataItem::refresh()')
program = r'''
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <vector>
using ecmcDataUpdatedCallback = void (*)(uint8_t *, size_t, int, void *);
struct ecmcDataItem {
  int callbackFuncsMaxIndex_ = -1;
  ecmcDataUpdatedCallback callbackFuncs_[3] = {};
  void *callbackObjs_[3] = {};
  uint8_t value = 7;
  struct { uint8_t *data; size_t dataSize; int dataType; } dataItem_{&value,1,42};
  virtual void refresh();
};
struct ecmcAsynDataItem : ecmcDataItem {
  void refresh() override;
};
''' + base + refresh + r'''
void subscriber(uint8_t *data, size_t bytes, int type, void *obj) {
  assert(*data == 7 && bytes == 1 && type == 42);
  auto *trace = static_cast<std::vector<int> *>(obj);
  trace->push_back(1);
}
struct Derived : ecmcAsynDataItem {
  int calls = 0;
  void refresh() override { ++calls; ecmcAsynDataItem::refresh(); }
};
int main() {
  Derived item;
  ecmcDataItem &dispatch = item;
  std::vector<int> trace;
  dispatch.refresh();
  assert(item.calls == 1 && trace.empty());
  item.callbackFuncs_[0] = subscriber;
  item.callbackObjs_[0] = &trace;
  item.callbackFuncs_[2] = subscriber;
  item.callbackObjs_[2] = &trace;
  item.callbackFuncsMaxIndex_ = 2;
  dispatch.refresh();
  assert(item.calls == 2 && trace.size() == 2);
  item.callbackFuncs_[0] = nullptr;
  dispatch.refresh();
  assert(item.calls == 3 && trace.size() == 3);
  item.callbackFuncs_[2] = nullptr;
  item.callbackFuncsMaxIndex_ = -1;
  dispatch.refresh();
  assert(item.calls == 4 && trace.size() == 3);
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'dispatch.cpp'
    exe = Path(directory) / 'dispatch'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('Asyn subscriber dispatch: empty, sparse, removed and derived callbacks passed.')
