#!/usr/bin/env python3
"""Exercise startup SDO limit resolution without a physical EtherCAT master."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
ethercat = root / 'devEcmcSup/ethercat'
master = (ethercat / 'ecmcEc.cpp').read_text()
slave = (ethercat / 'ecmcEcSlave.cpp').read_text()
check = master[master.index('int ecmcEc::addStartupSdoU32SumCheck('):
               master.index('int ecmcEc::activate()')]
lookup = slave[slave.index('int ecmcEcSlave::startupU32('):]
activate = master[master.index('int ecmcEc::activate()'):master.index('  ECMC_RT_LOG_ETHERCAT_DEBUG', master.index('int ecmcEc::activate()'))]
assert activate.index('if (sumError) return sumError;') < activate.index('sdoQueue_.prepareStartup()')

fixture = r'''
#include <cassert>
#include <cstdio>
#include <cstdint>
#include <vector>
#include "ecmcSdoQueue.h"
#define LOGERR(...) ((void)0)
constexpr int ERROR_EC_SDO_CONFIG_CONFLICT = 42;
constexpr int ERROR_EC_SDO_STARTUP_SUM_CHECK = 43;
constexpr int slaveId = 20;
struct ecmcEcSlave {
  struct Write { uint16_t index; int subindex; bool isU32; uint32_t value; };
  std::vector<Write> startupSdoWrites_;
  int startupU32(uint16_t index, uint8_t subindex, uint32_t &value) const;
};
struct ecmcEc {
  struct StartupSdoU32SumCheck {
    int slave;
    uint16_t indices[2];
    uint8_t subindices[2];
    uint32_t maxEach;
    uint32_t maxSum;
  };
  std::vector<StartupSdoU32SumCheck> startupSdoU32SumChecks_;
  ecmcSdoQueue sdoQueue_{-1};
  ecmcEcSlave slave;
  int masterIndex_ = 0;
  void *master_ = nullptr;
  ecmcEcSlave *findSlave(int id) { return id == slaveId ? &slave : nullptr; }
  int addStartupSdoU32SumCheck(int, int, int, int, int, int, int);
  int validateStartupSdoU32Sums();
  int activate();
};
unsigned uploads = 0;
uint32_t storedCurrent = 1000;
size_t uploadSize = 4;
int ecrt_master_sdo_upload(void *, uint16_t id, uint16_t index, uint8_t sub, uint8_t *data,
                          size_t capacity, size_t *received, uint32_t *) {
  assert(id == slaveId && index == 0x8111 && sub == 0x34 && capacity == 4);
  ++uploads;
  *received = uploadSize;
  for (unsigned i = 0; i < 4; ++i) data[i] = (storedCurrent >> (8*i)) & 0xff;
  return 0;
}
uint32_t EC_READ_U32(const uint8_t *data) {
  uint32_t value = 0;
  for (unsigned i = 0; i < 4; ++i) value |= static_cast<uint32_t>(data[i]) << (8*i);
  return value;
}
struct Target : ecmcSdoQueueTarget {
  bool u32 = true;
  unsigned registered = 0;
  int beginQueuedTransfer(bool, uint64_t) override { return 0; }
  int pollQueuedTransfer(bool *) override { return 0; }
  void queuedRequestAccepted() override {}
  void queuedRequestComplete(int) override {}
  int configureStartupWrite(uint64_t) override { ++registered; return 0; }
  bool startupIsU32() const override { return u32; }
  uint64_t startupAddress() const override { return (uint64_t{slaveId} << 24) | 0x801134; }
};
'''
checks = r'''
int main() {
  ecmcEc normal;
  assert(normal.addStartupSdoU32SumCheck(21, 0x8011, 0x34, 0x8111, 0x34, 5000, 6000));
  assert(!normal.addStartupSdoU32SumCheck(slaveId, 0x8011, 0x34, 0x8111, 0x34, 5000, 6000));
  auto &writes = normal.slave.startupSdoWrites_;
  // Channel 2 first, then duplicate channel 1 writes.
  writes = {{0x8111, 0x34, true, 2500}, {0x8011, 0x34, true, 3000}};
  assert(!normal.validateStartupSdoU32Sums());
  writes.push_back({0x8011, 0x34, true, 4000});
  assert(normal.validateStartupSdoU32Sums() && uploads == 0);
  Target target;
  assert(!normal.sdoQueue_.submit(target, true, 2000));
  assert(!normal.sdoQueue_.submit(target, true, 4000));
  assert(normal.activate() && target.registered == 0);
  assert(!normal.sdoQueue_.submit(target, true, 3500));
  target.u32 = false;
  assert(normal.activate() && target.registered == 0);
  target.u32 = true;
  assert(!normal.activate() && target.registered == 3);

  ecmcEc fan;
  assert(!fan.addStartupSdoU32SumCheck(slaveId, 0x8011, 0x34, 0x8111, 0x34, 6000, 10000));
  auto &fanWrites = fan.slave.startupSdoWrites_;
  fanWrites = {{0x8011, 0x34, true, 6000}, {0x8111, 0x34, true, 4000}};
  assert(!fan.validateStartupSdoU32Sums());
  fanWrites.back().value = 4001;
  assert(fan.validateStartupSdoU32Sums());
  fanWrites.back().value = 1;
  fanWrites.front().value = 6001;
  assert(fan.validateStartupSdoU32Sums());
  fanWrites.front().value = 6000;
  fanWrites.push_back({0x8111, -1, false, 0});
  assert(fan.validateStartupSdoU32Sums() && uploads == 0);
  fanWrites.resize(1);
  assert(!fan.validateStartupSdoU32Sums() && uploads == 1);
  uploadSize = 2;
  assert(fan.validateStartupSdoU32Sums() && uploads == 2);
}
'''
with tempfile.TemporaryDirectory() as temp:
    source = Path(temp) / 'startup_sum.cpp'
    binary = Path(temp) / 'startup_sum'
    source.write_text(fixture + lookup + check + activate + '\nreturn 0;\n}\n' + checks)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra',
                    '-I', str(ethercat), str(source), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print('Startup SDO sums: write ordering, fan limits, stored values and rejection before queue preparation passed.')
