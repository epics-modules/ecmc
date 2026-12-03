"""Exercise the production mailbox without EPICS or hardware."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    source = Path(tmp) / "test.cpp"
    source.write_text(r'''
#include "ecmcPlcWriteMailbox.h"
#include <cassert>
#include <limits>
#include <thread>
int main() {
  using M = ecmcPlcWrite::Mailbox;
  M m;
  double value = 0;
  int lookups = 0;
  auto resolve = [&]() { ++lookups; return &value; };
  assert(!m.submit(1, 42, resolve));
  assert(lookups == 0);
  m.open();
  assert(!m.submit(1, std::numeric_limits<double>::infinity(), resolve));
  assert(!m.submit(1, 42, []() -> double* { return nullptr; }));
  assert(m.submit(1, 42, resolve));
  assert(m.status(1) == M::Pending && value == 0);
  assert(!m.submit(2, 99, resolve));
  assert(lookups == 1);
  std::thread rt([&]() { m.apply(); });
  rt.join();
  assert(value == 42 && m.status(1) == M::Applied);
  value = 7;
  m.apply();
  assert(value == 7 && lookups == 1);
  assert(!m.submit(1, 99, resolve));
  assert(m.submit(2, 88, resolve));
  m.close();
  m.apply();
  assert(value == 7 && m.status(2) == M::Cancelled);
  assert(!m.submit(3, 99, resolve));
  m.open();
  assert(!m.submit(2, 99, resolve));
  assert(m.submit(3, 99, resolve));
  m.apply();
  assert(value == 99 && m.lastToken() == 3);
}
''')
    binary = str(Path(tmp) / "test")
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++11", "-pthread",
                    "-I" + str(root / "devEcmcSup/plc"),
                    str(source), "-o", binary], check=True)
    subprocess.run([binary], check=True)
print("PLC write mailbox tests passed")
