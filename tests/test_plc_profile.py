"""Exercise the PLC profile mailbox and reset without EPICS."""
from pathlib import Path
import subprocess, tempfile, os
root=Path(__file__).resolve().parents[1]/'devEcmcSup'
with tempfile.TemporaryDirectory() as tmp:
    src=Path(tmp)/'test.cpp'
    src.write_text(r'''
#include "ecmcPlcProfile.h"
#include <cassert>
int main() {
  using namespace ecmcPlcProfile;
  assert(command(0)==0);
  enable(0,true);
  assert(command(0)==1);
  Statistics s;
  assert(!collect(0,s));
  Clock::time_point t[5];
  for(int i=0;i<5;++i) t[i]=Clock::time_point{}+std::chrono::nanoseconds(i*100);
  record(0,command(0),t);
  assert(collect(0,s) && s.scans==1 && s.sum[0]==100 && s.maximum[4]==400);
  record(0,command(0),t);
  reset(0);
  assert(!collect(0,s));
  record(0,command(0),t);
  assert(collect(0,s) && s.scans==1 && s.generation==2);
  enable(0,false);
  assert(!(command(0)&1u));
  assert(command(1)==0);
}
''')
    exe=Path(tmp)/'test'
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++11','-Wall','-Wextra','-Werror',
                    '-I'+str(root/'plc'),'-I'+str(root/'main'),str(src),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('PLC profile mailbox and reset passed.')
