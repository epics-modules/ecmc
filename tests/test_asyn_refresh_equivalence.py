#!/usr/bin/env python3
"""Compare actual refresh code with the pre-optimization implementation."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'devEcmcSup/com'
source = (root / 'ecmcAsynDataItem.cpp').read_text()
signature = 'int ecmcAsynDataItem::refreshParam(int force, uint8_t *data, size_t bytes)'
start = source.index(signature)
production = source[start:source.index('\n}', start) + 2]
legacy = "int ecmcAsynDataItem::refreshParam(int force, uint8_t *data, size_t bytes) {\n  // set data pointer and size if param is not initialized (linked to record)\n  dataItem_.data     = data;\n  dataItem_.dataSize = bytes;\n\n  /** Just asyn related below so call refresh() here\n  * (which calls baseclass::refresh) to update other data subscribers!\n  */\n  refresh();\n\n  // Do not update if not linked to epics-record\n  if (!paramInfo_.initialized) {\n    return 0;\n  }\n\n\n  const int sampleTimeCycles = paramInfo_.sampleTimeCycles;\n  if (!force) {\n    if (sampleTimeCycles < 0) {\n      return ERROR_ASYN_NOT_REFRESHED_RETURN;\n    }\n\n    if ((sampleTimeCycles >= 0) &&\n        (asynUpdateCycleCounter_ < sampleTimeCycles - 1)) {\n      asynUpdateCycleCounter_++;\n      return ERROR_ASYN_NOT_REFRESHED_RETURN;  // Not refreshed\n    }\n  }\n\n  if (data == 0) {\n    return ERROR_ASYN_DATA_NULL;\n  }\n\n  if ((bytes > ecmcMaxSize_) && arrayCheckSize_) {\n    bytes = ecmcMaxSize_;\n  }\n\n  dataItem_.dataSize = bytes;\n\n  asynStatus stat = asynError;\n  const int paramIndex = paramInfo_.index;\n  const asynParamType asynType = paramInfo_.asynType;\n\n  switch (asynType) {\n  case asynParamUInt32Digital:\n    stat = asynPortDriver_->setUIntDigitalParam(ECMC_ASYN_DEFAULT_LIST,\n                                                paramIndex,\n                                                *((epicsInt32 *)data),\n                                                0xFFFFFFFF);\n    break;\n\n  case asynParamInt32:\n\n    switch (dataItem_.dataType) {\n    case ECMC_EC_S8:\n      stat = asynPortDriver_->setIntegerParam(ECMC_ASYN_DEFAULT_LIST,\n                                              paramIndex,\n                                              *((epicsInt8 *)data));\n      break;\n\n    case ECMC_EC_S16:\n      stat = asynPortDriver_->setIntegerParam(ECMC_ASYN_DEFAULT_LIST,\n                                              paramIndex,\n                                              *((epicsInt16 *)data));\n      break;\n\n    default:\n      stat = asynPortDriver_->setIntegerParam(ECMC_ASYN_DEFAULT_LIST,\n                                              paramIndex,\n                                              *((epicsInt32 *)data));\n    }\n    break;\n\n  case asynParamFloat64:\n\n    if (paramInfo_.cmdInt64ToFloat64) {\n      if (dataItem_.dataSize == sizeof(int64_t)) {\n        stat = asynPortDriver_->setDoubleParam(ECMC_ASYN_DEFAULT_LIST,\n                                               paramIndex,\n                                               static_cast<epicsFloat64>(*(\n                                                                           int64_t\n                                                                           *)\n                                                                         data));\n        break;\n      }\n    }\n\n    if (paramInfo_.cmdUint64ToFloat64) {\n      if (dataItem_.dataSize == sizeof(uint64_t)) {\n        stat = asynPortDriver_->setDoubleParam(ECMC_ASYN_DEFAULT_LIST,\n                                               paramIndex,\n                                               static_cast<epicsFloat64>(*(\n                                                                           uint64_t\n                                                                           *)\n                                                                         data));\n        break;\n      }\n    }\n\n    if (paramInfo_.cmdUint32ToFloat64) {\n      if (dataItem_.dataSize == sizeof(uint32_t)) {\n        stat = asynPortDriver_->setDoubleParam(ECMC_ASYN_DEFAULT_LIST,\n                                               paramIndex,\n                                               static_cast<epicsFloat64>(*(\n                                                                           uint32_t\n                                                                           *)\n                                                                         data));\n        break;\n      }\n    }\n\n    if (paramInfo_.cmdFloat64ToInt32) {\n      if (dataItem_.dataSize == sizeof(double)) {\n        stat = asynPortDriver_->setIntegerParam(ECMC_ASYN_DEFAULT_LIST,\n                                                paramIndex,\n                                                static_cast<epicsInt32>(*(\n                                                                          double\n                                                                          *)\n                                                                        data));\n        break;\n      }\n    }\n\n    if (dataItem_.dataType == ECMC_EC_F32) {\n      stat = asynPortDriver_->setDoubleParam(ECMC_ASYN_DEFAULT_LIST,\n                                             paramIndex,\n                                             static_cast<epicsFloat64>(*(float\n                                                                         *)data));\n      break;\n    }\n\n    stat = asynPortDriver_->setDoubleParam(ECMC_ASYN_DEFAULT_LIST,\n                                           paramIndex,\n                                           *((epicsFloat64 *)data));\n    break;\n\n  case asynParamInt8Array:\n    stat = asynPortDriver_->doCallbacksInt8Array((epicsInt8 *)data,\n                                                 bytes,\n                                                 paramIndex,\n                                                 0);\n    break;\n\n  case asynParamInt16Array:\n    stat = asynPortDriver_->doCallbacksInt16Array((epicsInt16 *)data,\n                                                  bytes / sizeof(epicsInt16),\n                                                  paramIndex,\n                                                  0);\n    break;\n\n  case asynParamInt32Array:\n    stat = asynPortDriver_->doCallbacksInt32Array((epicsInt32 *)data,\n                                                  bytes / sizeof(epicsInt32),\n                                                  paramIndex,\n                                                  0);\n    break;\n\n  case asynParamFloat32Array:\n    stat = asynPortDriver_->doCallbacksFloat32Array((epicsFloat32 *)data,\n                                                    bytes / sizeof(epicsFloat32),\n                                                    paramIndex,\n                                                    0);\n    break;\n\n  case asynParamFloat64Array:\n    stat = asynPortDriver_->doCallbacksFloat64Array((epicsFloat64 *)data,\n                                                    bytes / sizeof(epicsFloat64),\n                                                    paramIndex,\n                                                    0);\n    break;\n\n#ifdef ECMC_ASYN_ASYNPARAMINT64\n  case asynParamInt64:\n    stat = asynPortDriver_->setInteger64Param(ECMC_ASYN_DEFAULT_LIST,\n                                              paramIndex,\n                                              *((epicsInt64 *)data));\n    break;\n\n  case asynParamInt64Array:\n    stat = asynPortDriver_->doCallbacksInt64Array((epicsInt64 *)data,\n                                                  bytes / sizeof(epicsInt64),\n                                                  paramIndex,\n                                                  0);\n    break;\n#endif // ECMC_ASYN_ASYNPARAMINT64\n\n  default:\n    return ERROR_ASYN_DATA_TYPE_NOT_SUPPORTED;\n\n    break;\n  }\n\n  asynUpdateCycleCounter_ = 0;\n\n  if (stat != asynSuccess) {\n    asynPrint(\n      asynPortDriver_->getTraceAsynUser(),\n      ASYN_TRACE_ERROR,\n      \"ecmcAsynDataItem::refreshParam: ERROR: Refresh failed for parameter %s, bytes %zu, force %d, sample time %d (0x%x).\\n\",\n      getName(),\n      bytes,\n      force,\n      paramInfo_.sampleTimeCycles,\n      ERROR_ASYN_REFRESH_FAIL);\n    return ERROR_ASYN_REFRESH_FAIL;\n  }\n  return 0;\n}".replace('::refreshParam(', '::legacyRefresh(')
fixture = r'''
#include <cassert>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <vector>
#include <thread>
#include "ecmcAsynRefreshCycle.h"
using epicsInt8=int8_t; using epicsInt16=int16_t; using epicsInt32=int32_t;
using epicsInt64=int64_t; using epicsFloat32=float; using epicsFloat64=double;
using asynStatus=int;
enum { asynSuccess=0, asynError=1, ECMC_ASYN_DEFAULT_LIST=0, ASYN_TRACE_ERROR=1,
       ERROR_ASYN_NOT_REFRESHED_RETURN=-1, ERROR_ASYN_DATA_NULL=2,
       ERROR_ASYN_DATA_TYPE_NOT_SUPPORTED=3, ERROR_ASYN_REFRESH_FAIL=4 };
enum { ECMC_EC_S8, ECMC_EC_S16, ECMC_EC_F32, ECMC_EC_OTHER };
enum asynParamType { asynParamUInt32Digital, asynParamInt32, asynParamFloat64,
  asynParamInt8Array, asynParamInt16Array, asynParamInt32Array,
  asynParamFloat32Array, asynParamFloat64Array, asynParamInt64,
  asynParamInt64Array, unknown };
namespace ecmcThreadTiming { inline void noteScalarRefresh() {} }
void asynPrint(void *, int, const char *, ...) {}
struct Port {
  int result=0;
  std::vector<unsigned char> trace;
  template<class T> int record(int kind, int index, const T *ptr, size_t n) {
    trace.push_back(static_cast<unsigned char>(kind));
    trace.push_back(static_cast<unsigned char>(index));
    trace.push_back(static_cast<unsigned char>(n));
    auto *b=reinterpret_cast<const unsigned char*>(ptr);
    trace.insert(trace.end(), b, b+n*sizeof(T));
    return result;
  }
  int setUIntDigitalParam(int, int index, uint32_t v, uint32_t mask) {
    assert(mask==0xffffffff); return record(1,index,&v,1);
  }
  int setIntegerParam(int,int index,int32_t v) { return record(2,index,&v,1); }
  int setDoubleParam(int,int index,double v) { return record(3,index,&v,1); }
  int setInteger64Param(int,int index,int64_t v) { return record(4,index,&v,1); }
#define ARRAY(NAME,T,K) int doCallbacks##NAME##Array(T *p,size_t n,int i,int a) { assert(a==0); return record(K,i,p,n); }
  ARRAY(Int8,int8_t,5) ARRAY(Int16,int16_t,6) ARRAY(Int32,int32_t,7)
  ARRAY(Float32,float,8) ARRAY(Float64,double,9) ARRAY(Int64,int64_t,10)
#undef ARRAY
  void *getTraceAsynUser() { return nullptr; }
};
struct ecmcAsynDataItem {
  Port *asynPortDriver_;
  struct { uint8_t *data=nullptr; size_t dataSize=0; int dataType=ECMC_EC_OTHER; } dataItem_;
  struct { int initialized=1, sampleTimeCycles=1,index=7;
    asynParamType asynType=asynParamFloat64;
    bool cmdInt64ToFloat64=false,cmdUint64ToFloat64=false,
      cmdUint32ToFloat64=false,cmdFloat64ToInt32=false; } paramInfo_;
  int asynUpdateCycleCounter_=0, arrayCheckSize_=0, subscribers=0;
  bool preserveRefreshPhase_=false;
  size_t ecmcMaxSize_=16, subscriberBytes=0;
  explicit ecmcAsynDataItem(Port *p):asynPortDriver_(p) {}
  void refresh() { ++subscribers; subscriberBytes=dataItem_.dataSize; asynPortDriver_->trace.push_back(0xff); }
  const char *getName() { return "test"; }
  int refreshParam(int,uint8_t*,size_t);
  int legacyRefresh(int,uint8_t*,size_t);
};
'''
checks = r'''
template<class T> void check(asynParamType type,int dt,T value,size_t bytes,unsigned flags) {
  Port p,q;
  ecmcAsynDataItem a(&p),b(&q);
  a.paramInfo_.asynType=type; a.dataItem_.dataType=dt;
  a.paramInfo_.cmdInt64ToFloat64=flags&1;
  a.paramInfo_.cmdUint64ToFloat64=flags&2;
  a.paramInfo_.cmdUint32ToFloat64=flags&4;
  a.paramInfo_.cmdFloat64ToInt32=flags&8;
  b.paramInfo_=a.paramInfo_; b.dataItem_.dataType=dt;
  auto *data=reinterpret_cast<uint8_t*>(&value);
  for(int clamp: {0,1}) {
    a.arrayCheckSize_=b.arrayCheckSize_=clamp;
    a.ecmcMaxSize_=b.ecmcMaxSize_=bytes>1?bytes-1:bytes;
    // Clamp only array transports: scalar data widths must remain valid.
    if(clamp && (type<asynParamInt8Array || type==asynParamInt64 || type==unknown)) continue;
  for(int sample: {-1,0,1,3}) {
    a.paramInfo_.sampleTimeCycles=b.paramInfo_.sampleTimeCycles=sample;
    for(int i=0;i<9;++i) {
      a.paramInfo_.initialized=b.paramInfo_.initialized=(i!=1);
      p.result=q.result=(i==7?1:0);
      int force=(i%4==0);
      auto *ptr=i==8?nullptr:data;
      int x=a.refreshParam(force,ptr,bytes),y=b.legacyRefresh(force,ptr,bytes);
      assert(x==y && p.trace==q.trace);
      assert(a.asynUpdateCycleCounter_==b.asynUpdateCycleCounter_);
      assert(a.subscribers==b.subscribers && a.subscriberBytes==b.subscriberBytes);
      assert(a.dataItem_.data==b.dataItem_.data && a.dataItem_.dataSize==b.dataItem_.dataSize);
    }
  }
  }
}
void checkPhase() {
  for (int period : {2, 5, 10, 20, 100}) {
    for (int phase=0; phase<period; ++phase) {
      Port p,q;
      ecmcAsynDataItem a(&p),b(&q);
      a.paramInfo_.sampleTimeCycles=b.paramInfo_.sampleTimeCycles=period;
      a.asynUpdateCycleCounter_=b.asynUpdateCycleCounter_=phase;
      a.preserveRefreshPhase_=true;
      double value=1.25;
      auto *data=reinterpret_cast<uint8_t*>(&value);
      for (int cycle=0; cycle<3*period; ++cycle) {
        if (cycle%3==0) {
          const int before=a.asynUpdateCycleCounter_;
          assert(a.refreshParam(1,data,sizeof(value))==0);
          assert(a.asynUpdateCycleCounter_==before);
        }
        assert(a.refreshParam(0,data,sizeof(value))==
               b.refreshParam(0,data,sizeof(value)));
        assert(a.asynUpdateCycleCounter_==b.asynUpdateCycleCounter_);
      }
    }
  }
}
void checkFixedPhase() {
  using namespace ecmcAsynRefreshCycle;
  for (int period : {2,5,10,20,100}) {
    table.registerPeriod(static_cast<unsigned>(period));
    for (int phase=0;phase<period;++phase) {
      Port p;
      ecmcAsynDataItem a(&p);
      a.paramInfo_.sampleTimeCycles=period;
      a.asynUpdateCycleCounter_=encode(static_cast<unsigned>(phase));
      a.preserveRefreshPhase_=true;
      double value=1.25;
      auto *data=reinterpret_cast<uint8_t*>(&value);
      // Include cycle numbers beyond the 32-bit wrap boundary.
      for (uint64_t cycle=(uint64_t(1)<<32)-100;cycle<(uint64_t(1)<<32)+300;++cycle) {
        reference().begin(cycle);
        if (cycle%7==0) continue; // missed producer invocation
        if (cycle%3==0) {
          assert(a.refreshParam(1,data,sizeof(value))==0);
          if (cycle%2==0) continue; // forced refresh replaces normal invocation
        }
        assert(a.refreshParam(0,data,sizeof(value))==
               (cycle%period==static_cast<unsigned>(phase)?0:ERROR_ASYN_NOT_REFRESHED_RETURN));
        assert(a.asynUpdateCycleCounter_==encode(static_cast<unsigned>(phase)));
      }
      reference().active=false;
      assert(a.refreshParam(0,data,sizeof(value))==ERROR_ASYN_NOT_REFRESHED_RETURN);
      assert(a.refreshParam(1,data,sizeof(value))==0);
      assert(a.asynUpdateCycleCounter_==encode(static_cast<unsigned>(phase)));
    }
  }
}
void checkPhaseTable() {
  using namespace ecmcAsynRefreshCycle;
  const unsigned periods[]={2,5,10,20,100,4096,4097,1000000};
  for (unsigned p:periods) table.registerPeriod(p);
  const unsigned count=table.count.load();
  for (unsigned p:periods) table.registerPeriod(p);
  assert(table.count.load()==count);
  for (uint64_t cycle=(uint64_t(1)<<32)-10;cycle<(uint64_t(1)<<32)+100;++cycle) {
    reference().begin(cycle);
    for (unsigned p:periods) {
      const unsigned phase=static_cast<unsigned>(cycle%p);
      assert(due(static_cast<int>(p),encode(phase)));
      assert(!due(static_cast<int>(p),encode((phase+1)%p)));
    }
  }
  // Non-RT callers must not publish even when the global table matches.
  reference().begin(123);
  std::thread other([]{
    assert(!due(10,encode(3)));
    assert(!due(4097,encode(123)));
  });
  other.join();
  reference().active=false;
  assert(!due(10,encode(3)));
}
int main() {
  checkPhaseTable();
  checkFixedPhase();
  checkPhase();
  check(asynParamFloat64,ECMC_EC_OTHER,1.25,8,0);
  check(asynParamFloat64,ECMC_EC_OTHER,-123.75,8,8);
  check(asynParamFloat64,ECMC_EC_OTHER,int64_t(-123456789),8,1);
  check(asynParamFloat64,ECMC_EC_OTHER,uint64_t(123456789),8,2);
  check(asynParamFloat64,ECMC_EC_OTHER,uint32_t(1234567),4,4);
  check(asynParamFloat64,ECMC_EC_F32,1.25f,4,0);
  check(asynParamFloat64,ECMC_EC_OTHER,int64_t(-10),8,15);
  check(asynParamFloat64,ECMC_EC_OTHER,uint32_t(42),4,15);
  check(asynParamInt32,ECMC_EC_S8,int8_t(-12),1,0);
  check(asynParamInt32,ECMC_EC_S16,int16_t(-1234),2,0);
  check(asynParamInt32,ECMC_EC_OTHER,int32_t(-123456),4,0);
  check(asynParamUInt32Digital,ECMC_EC_OTHER,int32_t(-1),4,0);
  check(asynParamInt8Array,ECMC_EC_OTHER,int64_t(123),8,0);
  check(asynParamInt16Array,ECMC_EC_OTHER,int64_t(123),8,0);
  check(asynParamInt32Array,ECMC_EC_OTHER,int64_t(123),8,0);
  check(asynParamFloat32Array,ECMC_EC_OTHER,int64_t(123),8,0);
  check(asynParamFloat64Array,ECMC_EC_OTHER,double(1.5),8,0);
#ifdef ECMC_ASYN_ASYNPARAMINT64
  check(asynParamInt64,ECMC_EC_OTHER,int64_t(-123),8,0);
  check(asynParamInt64Array,ECMC_EC_OTHER,int64_t(-123),8,0);
#endif
  check(unknown,ECMC_EC_OTHER,int64_t(0),8,0);
}
'''
with tempfile.TemporaryDirectory() as directory:
    cpp=Path(directory)/'refresh.cpp'
    exe=Path(directory)/'refresh'
    cpp.write_text(fixture+production+legacy+checks)
    for defines in ([], ['-DECMC_ASYN_ASYNPARAMINT64']):
        subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-O2',
                        '-Wall','-Wextra','-Werror','-fno-strict-aliasing',
                        *defines,'-pthread','-I',str(root),str(cpp),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
print('Asyn refresh: legacy-equivalent values, callback order, sampling, errors and optional int64 support.')
