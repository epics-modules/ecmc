"""Exercise the production thread timing window and bounded mailbox."""
from pathlib import Path
import subprocess, tempfile, os
root=Path(__file__).resolve().parents[1]/'devEcmcSup'
with tempfile.TemporaryDirectory() as tmp:
    src=Path(tmp)/'test.cpp'
    src.write_text(r'''
#include "ecmcThreadTiming.h"
#include <cassert>
int main() {
  using namespace ecmcThreadTiming;
  ecmcMainThreadDiag d{};
  Mailbox m;
  Window w;
  Snapshot s{};
  w.configure(false,3,d);
  assert(!w.tick(d,m,true) && !m.take(s));
  w.configure(true,3,d);
  assert(d.exec_min_ns==UINT32_MAX && d.exec_max_ns==0);
  d.exec_min_ns=10; d.exec_max_ns=100;
  assert(!w.tick(d,m)); assert(!w.tick(d,m)); assert(w.tick(d,m));
  assert(d.exec_min_ns==UINT32_MAX && d.exec_max_ns==0);
  d.exec_min_ns=20; d.exec_max_ns=200;
  assert(!w.tick(d,m)); assert(!w.tick(d,m)); assert(!w.tick(d,m));
  assert(d.exec_min_ns==20 && d.exec_max_ns==200); // full mailbox
  assert(m.take(s) && s[4]==10 && s[5]==100);
  assert(w.tick(d,m)); assert(m.take(s) && s[4]==20 && s[5]==200);
  d.latency_min_ns=1; d.latency_max_ns=2;
  d.period_min_ns=3; d.period_max_ns=4;
  d.exec_min_ns=5; d.exec_max_ns=6;
  d.send_min_ns=7; d.send_max_ns=8;
  assert(w.tick(d,m,true) && m.take(s));
  for(unsigned i=0;i<s.size();++i) assert(s[i]==i+1);
  assert(!m.take(s));
}
''')
    exe=Path(tmp)/'test'
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++11','-Wall','-Wextra','-Werror',
                    '-I'+str(root/'main'),str(src),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('Thread timing window and mailbox passed.')
