"""Hardware-free cumulative diagnostic counter regression."""
import os
import pathlib
import subprocess
import tempfile
root=pathlib.Path(__file__).resolve().parents[1]/'devEcmcSup'/'ethercat'
source=r'''
#include "ecmcEcDiagCounter.h"
#include <cassert>
#include <thread>
int main() {
  ecmcEcDiag::Counter a,b;
  assert(a.load()==0 && b.load()==0);
  std::thread producer([&]{ for(int i=1;i<=100000;++i) a.store(i); });
  int last=0;
  while(last<100000) {
    int now=a.load();
    assert(now>=last);
    last=now;
  }
  producer.join();
  assert(a.load()==100000 && b.load()==0);
  b.store(17);
  assert(b.load()==17 && a.load()==100000);
}
'''
with tempfile.TemporaryDirectory() as temp:
    cpp=pathlib.Path(temp)/'test.cpp'
    exe=pathlib.Path(temp)/'test'
    cpp.write_text(source)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++11','-Wall','-Wextra','-Werror','-pthread','-I',str(root),str(cpp),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
