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
  w.configure(3,d);
  assert(!w.profile.enabled);
  w.profile.record(100,2,true,5);
  assert(w.profile.dispatch.count==0);
  w.profile.enabled=true;
  uint32_t refreshes=0;
  noteScalarRefresh(); assert(refreshes==0);
  scalarRefreshCounter()=&refreshes;
  noteScalarRefresh(); noteScalarRefresh(); assert(refreshes==2);
  scalarRefreshCounter()=nullptr; noteScalarRefresh(); assert(refreshes==2);
  w.profile.record(50,0,true,5);
  w.profile.record(100,2,true,10);
  assert(d.exec_min_ns==UINT32_MAX && d.exec_max_ns==0);
  d.exec_min_ns=10; d.exec_max_ns=100;
  w.recordExecution(10); assert(!w.tick(d,m));
  w.recordExecution(100,true); assert(!w.tick(d,m));
  w.recordExecution(40); assert(w.tick(d,m));
  assert(d.exec_min_ns==UINT32_MAX && d.exec_max_ns==0);
  d.exec_min_ns=20; d.exec_max_ns=200;
  w.recordExecution(20); assert(!w.tick(d,m));
  w.recordExecution(200,true); assert(!w.tick(d,m));
  w.recordExecution(80); assert(!w.tick(d,m));
  assert(d.exec_min_ns==20 && d.exec_max_ns==200); // full mailbox
  assert(m.take(s) && s.extrema[4]==10 && s.extrema[5]==100);
  assert(s.executionSum==150 && s.executionCount==3);
  assert(s.profile.enabled && s.profile.dispatch.count==2 && s.profile.dispatch.sum==15);
  assert(s.profile.refreshCounts.sum==2 && s.profile.refreshCounts.maximum==2);
  assert(s.profile.cycles[0].sum==50 && s.profile.cycles[1].sum==100);
  assert(w.profile.enabled && w.profile.dispatch.count==0);
  assert(s.callbackGroups[0].sum==50 && s.callbackGroups[0].count==2 && s.callbackGroups[0].maximum==40);
  assert(s.callbackGroups[1].sum==100 && s.callbackGroups[1].count==1 && s.callbackGroups[1].maximum==100);
  w.recordExecution(100);
  assert(w.tick(d,m)); assert(m.take(s) && s.extrema[4]==20 && s.extrema[5]==200);
  assert(s.executionSum==400 && s.executionCount==4);
  assert(s.callbackGroups[0].sum==200 && s.callbackGroups[0].count==3 && s.callbackGroups[0].maximum==100);
  assert(s.callbackGroups[1].sum==200 && s.callbackGroups[1].count==1 && s.callbackGroups[1].maximum==200);
  d.latency_min_ns=1; d.latency_max_ns=2;
  d.period_min_ns=3; d.period_max_ns=4;
  d.exec_min_ns=5; d.exec_max_ns=6;
  d.send_min_ns=7; d.send_max_ns=8;
  assert(w.tick(d,m,true) && m.take(s));
  for(unsigned i=0;i<s.extrema.size();++i) assert(s.extrema[i]==i+1);
  assert(s.executionCount==0 && s.executionSum==0);
  for(const auto &g:s.callbackGroups) assert(g.count==0 && g.sum==0 && g.maximum==0);
  assert(!m.take(s));
  // Exact bucket boundaries, dispatch denominator, and disabled profiling.
  const uint32_t edges[]={0,9,10,19,20,49,50,79,80,UINT32_MAX};
  AsynProfile p;
  p.record(100,80,true,20);
  assert(p.workload[4].execution.count==0);
  p.enabled=true;
  for(unsigned i=0;i<10;++i) {
    assert(workloadBucket(edges[i])==i/2);
    p.record(100+i,edges[i],i%2==0,20+i);
  }
  for(unsigned i=0;i<5;++i) {
    const auto &b=p.workload[i];
    assert(b.execution.count==2 && b.execution.sum==201+4*i);
    assert(b.execution.maximum==101+2*i);
    assert(b.dispatch.count==1 && b.dispatch.sum==20+2*i);
  }
  p.reset();
  assert(p.enabled);
  for(const auto &b:p.workload) assert(b.execution.count==0 && b.dispatch.count==0);
  // A full mailbox must retain workload statistics until accepted.
  w.configure(1,d);
  w.profile.enabled=true;
  w.profile.record(100,9,true,10);
  assert(w.tick(d,m));
  w.profile.record(200,80,true,50);
  assert(!w.tick(d,m));
  w.profile.record(300,90,false,0);
  assert(m.take(s) && s.profile.workload[0].execution.count==1);
  assert(w.tick(d,m) && m.take(s));
  assert(s.profile.workload[4].execution.count==2);
  assert(s.profile.workload[4].execution.sum==500);
  assert(s.profile.workload[4].dispatch.count==1);
  assert(s.profile.workload[4].dispatch.maximum==50);
  assert(w.profile.workload[4].execution.count==0);
}
''')
    exe=Path(tmp)/'test'
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++11','-Wall','-Wextra','-Werror',
                    '-I'+str(root/'main'),str(src),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('Thread timing window and mailbox passed.')
