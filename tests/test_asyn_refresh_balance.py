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
#include <map>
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
  // Query and report paths must resolve to the same configuration key.
  char env[64];
  assert(objectGroupEnv("ax1",false,env));
  assert(std::strcmp(env,"ECMC_ASYN_GROUP_AX1")==0);
  assert(objectGroupEnv("ax1.pos.act",true,env));
  assert(std::strcmp(env,"ECMC_ASYN_GROUP_AX1")==0);
  assert(objectGroupEnv("ec0.s3",false,env));
  assert(std::strcmp(env,"ECMC_ASYN_GROUP_EC0_S3")==0);
  assert(objectGroupEnv("ec0.s3.positionActual01",true,env));
  assert(std::strcmp(env,"ECMC_ASYN_GROUP_EC0_S3")==0);
  assert(objectGroupEnv("ec2.s3",false,env));
  assert(std::strcmp(env,"ECMC_ASYN_GROUP_EC2_S3")==0);
  for (const char* invalid: {"", "ax", "ax-1", "ax2147483648",
                            "ax1.", "ax1.pos.act", "ec0.s",
                            "ec0.s-1", "ec0.s2147483648",
                            "ec2147483648.s1", "ec0.s3.extra",
                            "plcs.plc0", "ax1junk", "ec0.s3junk"})
    assert(!objectGroupEnv(invalid,false,env));
  assert(!objectGroupEnv(nullptr,false,env));
  assert(!objectGroupEnv("ax1",true,env));
  assert(!objectGroupEnv("ax1.",true,env));
  assert(!objectGroupEnv("ec0.s3.",true,env));
  int id=99;
  assert(parseGroup(nullptr,id) && id==-1);
  assert(parseGroup("-1",id) && id==-1);
  assert(parseGroup("0",id) && id==0);
  assert(parseGroup("5",id) && id==5);
  assert(parseGroup("1000",id) && id==1000);
  assert(parseGroup("2147483647",id) && id==2147483647);
  for (auto invalid: {"", "-2", "5.5", "5x", "2147483648"})
    assert(!parseGroup(invalid,id) && id==-1);
  using Key=std::pair<std::string,unsigned>;
  std::map<Key,unsigned> weights;
  const auto add=[&](const char* name,int group,unsigned period,unsigned weight) {
    weights[{groupKey(name,group),period}]+=weight;
  };
  add("ax1.",5,10,10);
  add("ax2.",5,10,10);
  add("ec0.s3.",5,10,5);
  add("ax3.",-1,10,10);
  add("ec0.s4.",-1,10,10);
  add("ax1.",5,20,3);
  assert(weights.size()==4);
  assert(weights.at(Key("group:5",10))==25);
  assert(weights.at(Key("group:5",20))==3);
  assert(groupKey("ax3.",-1)=="ax3.");
  std::vector<Group> grouped;
  for (auto entry:weights) grouped.push_back({entry.first.second,entry.second,0});
  assign(grouped);
  assert(grouped[0].phase!=grouped[1].phase);
  assert(grouped[0].phase!=grouped[2].phase);
  assert(grouped[1].phase!=grouped[2].phase);
  // Sparse IDs do not change workload size or phase assignment.
  auto sparse=weights;
  sparse.clear();
  for (const auto& entry:weights) {
    const auto& key=entry.first;
    sparse[{key.first=="group:5" ? groupKey("ax1.",1000) : key.first,
            key.second}]=entry.second;
  }
  std::vector<Group> sparseGroups;
  for (const auto& entry:sparse)
    sparseGroups.push_back({entry.first.second,entry.second,0});
  assign(sparseGroups);
  assert(sparseGroups.size()==grouped.size());
  for (unsigned i=0;i<grouped.size();++i)
    assert(sparseGroups[i].phase==grouped[i].phase);

  // Original object/period map versus new map with absent or default groups.
  std::map<Key,unsigned> original, defaults;
  const char* objects[]={"ax1.","ax2.","ax10.","ec0.s3.","ec0.s20."};
  for (unsigned i=0;i<5;++i) {
    for (unsigned period: {2u,10u,100u}) {
      const unsigned weight=(i+1)*period%17+1;
      original[{objects[i],period}]+=weight;
      int group=0;
      assert(parseGroup(i%2 ? "-1" : nullptr,group));
      defaults[{groupKey(objects[i],group),period}]+=weight;
    }
  }
  assert(original==defaults);
  std::vector<Group> before,after;
  for (const auto& entry:original)
    before.push_back({entry.first.second,entry.second,0});
  for (const auto& entry:defaults)
    after.push_back({entry.first.second,entry.second,0});
  assign(before);
  assign(after);
  for (unsigned i=0;i<before.size();++i)
    assert(before[i].phase==after[i].phase);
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
