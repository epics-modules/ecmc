#!/usr/bin/env python3
"""Compile only the standalone startup planner, not ECMC."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/com'
program = r'''
#include "ecmcAsynRefreshBalance.h"
#include <cassert>
using namespace ecmcAsynRefreshBalance;
int main() {
  auto m=mode(nullptr,nullptr,nullptr,nullptr);
  assert(m.valid && m.balanced && !m.slaves && !m.axes);
  // Explicit experimental settings still override the new default.
  m=mode(nullptr,"0","0","0");
  assert(m.valid && !m.balanced && !m.slaves && !m.axes);
  m=mode(nullptr,nullptr,"1",nullptr);
  assert(m.valid && !m.balanced && m.slaves && !m.axes);
  m=mode(nullptr,nullptr,nullptr,"1");
  assert(m.valid && !m.balanced && !m.slaves && m.axes);
  m=mode("balanced","0","0","0");
  assert(m.valid && m.balanced && !m.slaves && !m.axes);
  m=mode("off","1","1","1");
  assert(m.valid && !m.balanced && !m.slaves && !m.axes);
  m=mode("legacy",nullptr,nullptr,nullptr);
  assert(m.valid && !m.balanced && m.slaves && m.axes);
  m=mode(nullptr,"1","0","1");
  assert(m.valid && m.balanced && !m.slaves && m.axes);
  m=mode("typo","1","1","1");
  assert(!m.valid && !m.balanced && !m.slaves && !m.axes);
  std::vector<Group> g={{10,25,0},{10,20,0},{10,18,0},{10,17,0},
                        {10,10,0},{10,9,0},{10,5,0},{10,4,0}};
  assign(g);
  unsigned load[10]={};
  for (auto x:g) { assert(x.phase<x.period); load[x.phase]+=x.weight; }
  assert(*std::max_element(load,load+10)==25);
  std::vector<Group> mixed={{2,4,0},{5,8,0},{10,16,0},{20,22,0},
                            {100,50,0},{1000000,12,0},{1,8,0}};
  assign(mixed);
  auto copy=mixed; assign(copy);
  for (unsigned i=0;i<mixed.size();++i) {
    assert(mixed[i].phase<mixed[i].period);
    assert(mixed[i].phase==copy[i].phase);
  }
  assert(mixed.back().phase==0);
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp=Path(directory)/'balance.cpp'
    exe=Path(directory)/'balance'
    cpp.write_text(program)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++11','-Wall','-Wextra','-Werror',
                    '-I',str(root),str(cpp),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('Startup publication planner passed.')
