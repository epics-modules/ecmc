#!/usr/bin/env python3
"""Real simulation-record generator with controlled EPICS static-database calls.

DOC: simulation-io.md. Tests record definitions and independent simulation buffers, not
CA/PVA transport, EPICS record processing or real asyn conversion code.
"""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SUP = ROOT/'devEcmcSup'
headers = {
    'dbDefs.h': '#define PVNAME_STRINGSZ 61\n',
    'dbAccess.h': '#pragma once\nstruct DBBASE {};\nextern DBBASE *pdbbase;\n',
    'dbStaticLib.h': '''#pragma once
#include "dbAccess.h"
#include <cstdio>
struct DBENTRY {};
void dbInitEntry(DBBASE *, DBENTRY *);
void dbFinishEntry(DBENTRY *);
long dbFindRecordType(DBENTRY *, const char *);
long dbFindRecord(DBENTRY *, const char *);
long dbReadDatabaseFP(DBBASE **, FILE *, const char *, const char *);
''',
}
fixture = r'''
#include <cassert>
#include <chrono>
#include <thread>
#include <cstring>
#include <set>
#include <string>
#include "ecmcIoConfig.h"
#include "ecmcAsynPortDriver.h"
#include "ecmcDataLink.h"
#include "ecmcErrorsList.h"
#include "dbStaticLib.h"
DBBASE database, *pdbbase = &database;
app_mode_type appModeCmd = ECMC_MODE_CONFIG;
extern app_mode_type appModeStat;
bool iocRunning = false, failLoad = false;
extern "C" int ecmcIocRunning() { return iocRunning; }
std::vector<std::unique_ptr<ecmcSimulationDriver>> drivers;
const std::vector<std::unique_ptr<ecmcSimulationDriver>> &ecmcSimulationDrivers() { return drivers; }
std::set<std::string> records;
std::string definitions, missingType;
int loads = 0, dbEntries = 0;
void dbInitEntry(DBBASE *, DBENTRY *) { ++dbEntries; }
void dbFinishEntry(DBENTRY *) { --dbEntries; }
long dbFindRecordType(DBENTRY *, const char *name) { return missingType == name ? 1 : 0; }
long dbFindRecord(DBENTRY *, const char *name) { return records.count(name) ? 0 : 1; }
long dbReadDatabaseFP(DBBASE **, FILE *file, const char *, const char *) {
  ++loads;
  definitions.clear();
  char buffer[1024];
  while (const size_t n = fread(buffer,1,sizeof(buffer),file)) definitions.append(buffer,n);
  fclose(file); // Same ownership contract as EPICS dbReadDatabaseFP.
  if (failLoad) return 1;
  // The generator emits record(type,"name") declarations. Scan that fixed
  // syntax directly instead of instantiating the standard regex machinery.
  size_t offset = 0;
  while ((offset = definitions.find("record(", offset)) != std::string::npos) {
    const size_t typeStart = offset + 7;
    const size_t comma = definitions.find(',', typeStart);
    assert(comma != std::string::npos && comma > typeStart);
    assert(definitions.compare(comma + 1, 1, "\"") == 0);
    const size_t nameStart = comma + 2;
    const size_t nameEnd = definitions.find('"', nameStart);
    assert(nameEnd != std::string::npos && nameEnd > nameStart);
    assert(definitions.compare(nameEnd + 1, 1, ")") == 0);
    const std::string name = definitions.substr(nameStart, nameEnd - nameStart);
    assert(name.find('.') == std::string::npos);
    assert(records.insert(name).second);
    offset = nameEnd + 2;
  }
  return 0;
}
int main() {
  appModeStat = ECMC_MODE_CONFIG;
  ecmcAsynPortDriver port;
  drivers.emplace_back(new ecmcSimulationDriver(0,&port));
  auto &driver = *drivers[0];
  assert(driver.addDevice(0,14,2,123) == 0);
  assert(driver.addEntry(14,2,123,2,3,0,0,0,ECMC_EC_U16,"driveStatus01",true) == 0);
  assert(driver.addEntry(14,2,123,1,2,0,0,0,ECMC_EC_U16,"driveControl01",true) == 0);
  assert(driver.addEntry(14,2,123,2,3,0,0,0,ECMC_EC_S32,"positionActual01",true) == 0);
  assert(driver.addEntry(14,2,123,2,3,0,0,0,ECMC_EC_F32,"float32",true) == 0);
  assert(driver.addEntry(14,2,123,2,3,0,0,0,ECMC_EC_F64,"analogInput01",true) == 0);
  assert(driver.addEntry(14,2,123,2,3,0,0,0,ECMC_EC_U64,"timestamp01",true) == 0);
  assert(driver.addEntry(14,2,123,2,3,0,0,0,ECMC_EC_U32,"disabled",false) == 0);
  assert(driver.addAlias(14,"positionActual01","positionAlias") == 0);
  const char *prefix = "TEST:SIM:";
  // Preflight refuses names/types/collisions before adding any records/views.
  assert(loadSimulationRecords("bad\"prefix") != 0 && loads == 0);
  assert(loadSimulationRecords("bad.prefix:") != 0 && loads == 0);
  assert(loadSimulationRecords(std::string(60,'X').c_str()) != 0 && loads == 0);
  records.insert("TEST:SIM:ec0:s14:positionActual01-RB");
  assert(loadSimulationRecords(prefix) == ERROR_MAIN_SIM_RECORDS_LOAD_FAILED && loads == 0);
  assert(!port.find("sim.ec0.s14.driveStatus01"));
  records.clear(); missingType = "int64in";
  assert(loadSimulationRecords(prefix) == ERROR_MAIN_SIM_RECORDS_LOAD_FAILED && loads == 0);
  missingType.clear();
  records.insert("TEST:SIM:ec0:s14:driveControl01-Set");
  assert(loadSimulationRecords(prefix) == ERROR_MAIN_SIM_RECORDS_LOAD_FAILED && loads == 0);
  records.clear();
  const size_t originalCount = port.parameterCount();
  port.capacity = static_cast<int>(originalCount); // Main table is completely full.
  assert(loadSimulationRecords(prefix) == 0 && loads == 1 && dbEntries == 0);
  auto *simulationPort = port.auxiliary("SIM_TEST_SIM0");
  assert(simulationPort && simulationPort != &port);
  assert(port.parameterCount() == originalCount);
  assert(!port.find("sim.ec0.s14.driveStatus01"));
  assert(records.size() == 12); // Input injection/readback pairs and output Set/readback pair.
  assert(records.count("TEST:SIM:ec0:s14:driveStatus01"));
  assert(records.count("TEST:SIM:ec0:s14:driveStatus01-RB"));
  assert(records.count("TEST:SIM:ec0:s14:driveControl01"));
  assert(records.count("TEST:SIM:ec0:s14:driveControl01-Set"));
  assert(!records.count("TEST:SIM:ec0:s14:driveControl01-RB"));
  assert(!records.count("TEST:SIM:ec0:s14:ZERO") && !records.count("TEST:SIM:ec0:s14:disabled"));
  assert(definitions.find("record(mbboDirect,\"TEST:SIM:ec0:s14:driveStatus01\")") != std::string::npos);
  assert(definitions.find("record(mbbiDirect,\"TEST:SIM:ec0:s14:driveControl01\")") != std::string::npos);
  assert(definitions.find("record(mbboDirect,\"TEST:SIM:ec0:s14:driveControl01-Set\")") != std::string::npos);
  assert(definitions.find("record(longout,\"TEST:SIM:ec0:s14:positionActual01\")") != std::string::npos);
  assert(definitions.find("record(ao,\"TEST:SIM:ec0:s14:analogInput01\")") != std::string::npos);
  assert(definitions.find("record(int64out,\"TEST:SIM:ec0:s14:timestamp01\")") != std::string::npos);
  assert(definitions.find("@asynMask(SIM_TEST_SIM0,0,0xffffffff,1)") != std::string::npos);
  assert(definitions.find("field(NOBT,\"16\")") != std::string::npos);
  assert(definitions.find("field(PINI,\"NO\")") != std::string::npos);
  assert(loadSimulationRecords(prefix) == 0 && loads == 1); // No duplicates on repeat.
  assert(loadSimulationRecords("OTHER:") == ERROR_MAIN_IO_BACKEND_LOCKED);
  auto *status = simulationPort->find("sim.ec0.s14.driveStatus01");
  auto *control = simulationPort->find("sim.ec0.s14.driveControl01");
  auto *position = simulationPort->find("sim.ec0.s14.positionActual01");
  assert(status && status->writable && control && control->writable);
  assert(control->data != port.find("ec0.s14.driveControl01")->data);
  assert(position->data != port.find("ec0.s14.positionActual01")->data);
  ecmcDataLink encoder, drive;
  assert(encoder.setDataAtIndex(driver.findEntry(14,"positionActual01")->access,0,-1) == 0);
  assert(drive.setDataAtIndex(driver.findEntry(14,"driveControl01")->access,0,0) == 0);
  assert(driver.validate() == 0);
  auto write = [&](ecmcAsynDataItem *item, auto value, asynParamType type) {
    assert(simulationPort->lock()==asynSuccess);
    assert(item->handler && item->handler(&value, sizeof(value), type, item->context)==asynSuccess);
    simulationPort->unlock();
  };
  auto expect = [](ecmcAsynDataItem *item, uint64_t value) {
    for (int i=0; i<200 && item->published.load()!=value; ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    assert(item->published.load()==value);
    assert(item->rtCalls==0);
  };
  auto *f32 = simulationPort->find("sim.ec0.s14.float32");
  const double testFloat = 1.23456789;
  write(f32, testFloat, asynParamFloat64);
  driver.readInputs({},{});
  float rounded = float(testFloat);
  assert(driver.findEntry(14,"float32")->access->load<float>() == rounded);
  double expected = rounded;
  uint64_t expectedBits = 0;
  memcpy(&expectedBits, &expected, sizeof(expected));
  expect(f32, expectedBits);
  write(position, int32_t(10), asynParamInt32);
  write(position, int32_t(-123), asynParamInt32);
  double actual = 0;
  assert(encoder.readDataValueDouble(0,&actual) == 0 && actual == 0);
  driver.readInputs({},{});
  assert(encoder.readDataValueDouble(0,&actual) == 0 && actual == -123);
  expect(position, uint32_t(-123));
  assert(drive.writeDataValue(0,1) == 0);
  driver.writeOutputs({});
  expect(control, 1);

  // Block the auxiliary publisher across the final brake edge. Production
  // RT scans must finish without acquiring that port or calling its asyn API.
  simulationPort->lock();
  std::thread cyclic([&] {
    assert(drive.writeDataValue(0,0)==0);
    for (int i=0; i<500; ++i) {
      driver.readInputs({},{});
      driver.writeOutputs({});
    }
  });
  cyclic.join();
  assert(control->published.load()==1);
  simulationPort->unlock();
  expect(control, 0); // No more scans or changes needed.

  // Repeated final transitions with no subsequent RT scans: a publisher
  // must not lose the last value while its port is unavailable.
  for (unsigned round=0; round<12; ++round) {
    simulationPort->lock();
    std::thread burst([&] {
      for (unsigned i=0; i<100; ++i) {
        assert(drive.writeDataValue(0,i%2)==0);
        driver.readInputs({},{});
        driver.writeOutputs({});
      }
    });
    burst.join();
    simulationPort->unlock();
    expect(control, 1);
    assert(drive.writeDataValue(0,0)==0);
    driver.writeOutputs({});
    expect(control, 0);
  }

  write(control, uint32_t(1), asynParamUInt32Digital);
  driver.readInputs({},{});
  driver.writeOutputs({});
  expect(control, 1);
  assert(drive.writeDataValue(0,0)==0);
  driver.readInputs({},{});
  driver.writeOutputs({});
  expect(control, 0); // A manual write is not a persistent force.
  auto *stamp = simulationPort->find("sim.ec0.s14.timestamp01");
  uint64_t wide = UINT64_MAX;
  write(stamp, wide, asynParamInt64);
  driver.readInputs({},{});
  uint64_t exact = 0;
  assert(driver.findEntry(14,"timestamp01")->access->readValue(&exact) == 0 && exact == wide);
  expect(stamp, wide);
  // Race producer updates with scans. Never observe a torn 64-bit word,
  // and consume the last write even after the client becomes idle.
  constexpr uint64_t low = 0x00000000ffffffffULL, high = ~low;
  std::atomic<bool> done{false};
  std::thread producer([&] {
    for (unsigned i=0; i<10000; ++i) write(stamp, i%2 ? high : low, asynParamInt64);
    done.store(true);
  });
  do {
    driver.readInputs({},{});
    assert(driver.findEntry(14,"timestamp01")->access->readValue(&exact)==0);
    assert(exact==low || exact==high || exact==wide);
  } while (!done.load());
  producer.join();
  driver.readInputs({},{});
  assert(driver.findEntry(14,"timestamp01")->access->readValue(&exact)==0 && exact==high);
  expect(stamp, high);
  port.capacity += 1; // Existing legacy entry registration remains on the main port.
  assert(driver.addEntry(14,2,123,2,3,0,0,0,ECMC_EC_U8,"later",true) == 0);
  failLoad = true;
  assert(loadSimulationRecords(prefix) == ERROR_MAIN_SIM_RECORDS_LOAD_FAILED);
  failLoad = false;
  assert(loadSimulationRecords(prefix) == 0 && records.count("TEST:SIM:ec0:s14:later"));
  assert(driver.validate()==0); // Rebuild and restart without a second publisher.
  assert(drive.writeDataValue(0,1)==0);
  driver.writeOutputs({});
  expect(control, 1);
  iocRunning = true;
  assert(loadSimulationRecords(prefix) == ERROR_MAIN_APP_MODE_ALREADY_RUNTIME);
  iocRunning = false; appModeCmd = ECMC_MODE_RUNTIME;
  assert(loadSimulationRecords(prefix) == ERROR_MAIN_APP_MODE_ALREADY_RUNTIME);
  drivers.clear();
  assert(!position->data && !control->data && !status->data);
  assert(control->handler(&wide, sizeof(wide), asynParamUInt32Digital, control->context)==asynError);
}
'''
with tempfile.TemporaryDirectory(prefix='ecmc-simulation-records-') as directory:
    directory = Path(directory)
    for name, text in headers.items():
        (directory/name).write_text(text)
    cpp, exe = directory/'records.cpp', directory/'records'
    cpp.write_text(fixture)
    includes = [directory, ROOT/'tools/plc-test/offline', SUP/'com', SUP/'main', SUP/'misc', SUP/'motion']
    sources = [cpp, SUP/'main/ecmcSimulationRecords.cpp', SUP/'misc/ecmcSimulationDriver.cpp',
               SUP/'com/ecmcDataAccess.cpp', SUP/'com/ecmcDataItem.cpp', SUP/'com/ecmcDataLink.cpp',
               SUP/'main/ecmcError.cpp', ROOT/'tests/monitor/support.cpp']
    subprocess.run([os.environ.get('CXX','c++'), '-std=c++17','-O2','-Wall','-Wextra',
        '-pthread', '-DECMC_ASYN_ASYNPARAMINT64', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
        *['-I'+str(path) for path in includes], *map(str,sources), '-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True, timeout=15)
print('Simulation records: types, names, isolated buffers, permissions, preflight, lifecycle and output publication passed.')
