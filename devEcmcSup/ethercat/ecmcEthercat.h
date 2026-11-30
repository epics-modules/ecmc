/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcEthercat.h
*
*  Created on: Jan 10, 2019
*      Author: anderssandstrom
*
\*************************************************************************/

/**
\file
    @brief EtherCAT commands
*/

#ifndef ECMC_ETHERCAT_H_
#define ECMC_ETHERCAT_H_

#include "ecmcSdoApi.h"

#include "ecmcDefinitions.h"

# ifdef __cplusplus
extern "C" {
# endif  // ifdef __cplusplus

/** \brief Selects EtherCAT master to use.\n
 *
 *  \param[in] masterIndex EtherCAT master index.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Select /dev/EtherCAT0.\n
 *  "Cfg.EcSetMaster(0)" //Command string to ecmcCmdParser.c\n
 */
int ecSetMaster(int masterIndex);

/** \brief  Retry configuring slaves for an selected EtherCAT master.\n
 *
 * Via this method, the application can tell the master to bring all slaves to
 * OP state. In general, this is not necessary, because it is automatically
 * done by the master. But with special slaves, that can be reconfigured by
 * the vendor during runtime, it can be useful.
 *
 * \note  masterIndex is not used. Currently only one master is supported and
 * this master will be reset. The masterIndex is for future use.
 *
 *  \param[in] masterIndex EtherCAT master index.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Reset master. Master index is NOT currently supported.\n
 *  "Cfg.EcResetMaster(10)" //Command string to ecmcCmdParser.c\n
 */
int ecResetMaster(int masterIndex);

/** \brief Adds an EtherCAT slave to the hardware configuration.\n
 *
 * Each added slave will be assigned an additional index which will be zero for
 * the first successfully added slave and then incremented for each successful
 * call to "Cfg.EcAddSlave()".\n
 *
 * NOTE: if an complete entry needs to be configured the command
 * "Cfg.EcAddEntryComplete()" should be used. This command will add slave,
 * sync. manger, pdo and entry if needed.\n
 *
 *  \param alias Alias of slave. Set to zero to disable.\n
 *  \param slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = -1: Used to address the simulation slave. Only two
 *                           entries are configured, "ZERO" with default
 *                           value 0 and "ONE" with default value 1.\n
 *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param vendorId Identification value for slave vendor.\n
 *    vendorId = 0x2: Beckhoff.\n
 *    vendorId = 0x48554B: Kendrion Kuhnke Automation GmbH.\n
 *  \param productCode Product identification code. One or more allowed
 *    product codes can be supplied, separated by '|'. Product-specific
 *    minimum revisions can be supplied with productCode:revisionNum.\n
 *    productCode=0x13ed3052: EL5101 incremental encoder input.\n
 *
 * \note All configuration data can be found in the documentaion of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Add a EL5101 Beckhoff slave at slave position 1.\n
 *  "Cfg.EcAddSlave(0,1,0x2,0x13ed3052)" //Command string to ecmcCmdParser.c\n
 */
int ecAddSlave(uint16_t alias,
               uint16_t position,
               uint32_t vendorId,
               uint32_t productCode);

/// obsolete command. Use ecAddEntryComplete() command instead.\n
int ecAddSyncManager(int     slaveIndex,
                     int     direction,
                     uint8_t syncMangerIndex);

/// obsolete command. Use ecAddEntryComplete() command instead.\n
int ecAddPdo(int      slaveIndex,
             int      syncManager,
             uint16_t pdoIndex);

/** \breif Adds an EtherCAT slave to the hardware configuration.\n
 *
 * Each added slave will be assigned an additional index which will be zero for
 * the first successfully added slave and then incremented for each successful
 * call to "Cfg.EcAddSlave()".\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = -1: Used to address the global simulation slave.
 *                           Entries "ZERO" and "ONE" are configured by
 *                           default.\n
 *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] vendorId Identification value for slave vendor.\n
 *    vendorId = 0x2: Beckhoff.\n
 *    vendorId = 0x48554B: Kendrion Kuhnke Automation GmbH.\n
 *  \param[in] productCode Product identification code.\n
 *    productCode=0x13ed3052: EL5101 incremental encoder input.\n
 *  \param[in] direction Data transfer direction..\n
 *    direction  = 1:  Output (from master).\n
 *    direction  = 2:  Input (to master).\n
 *  \param[in] syncMangerIndex Index of sync manager.
 *  \param[in] pdoIndex Index of process data object. Needs to be entered
 *                           in hex format.\n
 *  \param[in] entryIndex Index of process data object entry. Needs to be
 *                           entered in hex format.\n
 *  \param[in] entrySubIndex Index of process data object sub entry.
 *                           Needs to be entered in hex format.\n
 *  \param[in] bits Bit count.\n
 *  \param[in] entryIDString Identification string used for addressing the
 *                           entry.\n
 *  \param[in] signedValue 1 if value is of signed type otherwise 0
 *
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Add an EtherCAT entry for the actual position of an EL5101
 * incremental encoder card.\n
 * "Cfg.EcAddEntryComplete(2,0x2,0x13ed3052,2,3,0x1a03,0x6010,0x10,16,POSITION)"
 * //Command string to ecmcCmdParser.c\n
 *
 * \note Example: Add an EtherCAT entry for the velocity setpoint of an EL7037
 * stepper drive card.\n
 * "Cfg.EcAddEntryComplete(7,0x2,0x1b7d3052,1,2,0x1604,0x7010,0x21,16,VELOCITY_SETPOINT)" //Command string to ecmcCmdParser.c\n
 */
int ecAddEntryComplete(
  uint16_t slaveBusPosition,
  uint32_t vendorId,
  uint32_t productCode,
  int      direction,
  uint8_t  syncMangerIndex,
  uint16_t pdoIndex,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  uint8_t  bits,
  char    *entryIDString,
  int      signedValue);

/** \brief Adds an EtherCAT slave to the hardware configuration.\n
 *
 * Each added slave will be assigned an additional index which will be zero for
 * the first successfully added slave and then incremented for each successful
 * call to "Cfg.EcAddSlave()".\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = -1: Used to address the simulation slave. Only two
 *                           entries are configured, "ZERO" with default
 *                           value 0 and "ONE" with default value 1.\n
 *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] vendorId Identification value for slave vendor.\n
 *    vendorId = 0x2: Beckhoff.\n
 *    vendorId = 0x48554B: Kendrion Kuhnke Automation GmbH.\n
 *  \param[in] productCode Product identification code.\n
 *    productCode=0x13ed3052: EL5101 incremental encoder input.\n
 *  \param[in] direction Data transfer direction..\n
 *    direction  = 1:  Output (from master).\n
 *    direction  = 2:  Input (to master).\n
 *  \param[in] syncMangerIndex Index of sync manager.
 *  \param[in] pdoIndex Index of process data object. Needs to be entered
 *                           in hex format.\n
 *  \param[in] entryIndex Index of process data object entry. Needs to be
 *                           entered in hex format.\n
 *  \param[in] entrySubIndex Index of process data object sub entry.
 *                           Needs to be entered in hex format.\n
 *  \param[in] dataType DataType of ethercat data:\n
 *                      B1:  1-bit\n
 *                      B2:  2-bits (lsb)\n
 *                      B3:  3-bits (lsb)\n
 *                      B4:  4-bits (lsb)\n
 *                      U8:  Unsigned 8-bit\n
 *                      S8:  Signed 8-bit\n
 *                      U16: Unsigned 16-bit\n
 *                      S16: Signed 16-bit\n
 *                      U32: Unsigned 32-bit\n
 *                      S32: Signed 32-bit\n
 *                      U64: Unsigned 64-bit\n
 *                      S64: Signed 64-bit\n
 *                      F32: Real 32-bit\n
 *                      F64: Double 64-bit\n
 *                      // Special datatypes with conversions (maps -+2^(n-1) to 0..2^n)
 *                      S8_TO_U8   : int8 converted to uint8 and adding 2^7 (make continious range)
 *                      S16_TO_U16 : int16 converted to uint16 and adding 2^15 (make continious range)
 *                      S32_TO_U32 : int32 converted to uint32 and adding 2^31 (make continious range)
 *                      S64_TO_U64 : int64 converted to uint64 and adding 2^63 (make continious range)
 *
 *  \param[in] entryIDString Identification string used for addressing the
 *                           entry.\n
 *  \param[in] updateInRT    1 if value should be updated in realtime 0\n
 *                           normally set to zero for entries that are\n
 *                           covered in memmaps.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Add an EtherCAT entry for the actual position of an EL5101
 * incremental encoder card.\n
* "Cfg.EcAddEntryDT(2,0x2,0x13ed3052,2,3,0x1a03,0x6010,0x10,U16,POSITION,1)"
 * //Command string to ecmcCmdParser.c\n
 *
 * \note Example: Add an EtherCAT entry for the velocity setpoint of an EL7037
 * stepper drive card.\n
* "Cfg.EcAddEntryDT(7,0x2,0x1b7d3052,1,2,0x1604,0x7010,0x21,S16,VELOCITY_SETPOINT,1)" //Command string to ecmcCmdParser.c\n
 */
int ecAddEntry(
  uint16_t slaveBusPosition,
  uint32_t vendorId,
  uint32_t productCode,
  int      direction,
  uint8_t  syncMangerIndex,
  uint16_t pdoIndex,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  char    *datatype,
  char    *entryIDString,
  int      updateInRealTime);

/** Add an entry from an already mapped fixed/read-only PDO.
 * The PDO is assigned to the SyncManager, but its mapping is not rewritten.
 */
int ecAddEntryFixed(
  uint16_t slaveBusPosition,
  uint32_t vendorId,
  uint32_t productCode,
  int      direction,
  uint8_t  syncMangerIndex,
  uint16_t pdoIndex,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  char    *datatype,
  char    *entryIDString,
  int      updateInRealTime);

/** Add an entry from a fixed/read-only PDO and register it by PDO position.
 * Use this for predefined optional PDOs that are not assigned at power-up.
 */
int ecAddEntryFixedPos(
  uint16_t slaveBusPosition,
  uint32_t vendorId,
  uint32_t productCode,
  int      direction,
  uint8_t  syncMangerIndex,
  uint16_t pdoIndex,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  char    *datatype,
  char    *entryIDString,
  unsigned int entryPosition,
  int      updateInRealTime);

/** \brief Adds an alias for an already configured EtherCAT entry.\n
 *
 *  The alias can be used anywhere the original entry name can be used,
 *  including EtherCAT links, PLC expressions, C++ logic item bindings, and
 *  EPICS/asyn record links.
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *  \param[in] entryIDString Existing entry identification string.\n
 *  \param[in] aliasIDString New alias identification string.\n
 *
 * \note Examples:\n
 * "Cfg.EcAddEntryAlias(1,analogInput01,ai01)"\n
 * "Cfg.EcAddEntryAlias(ec0.s1.analogInput01,ai01)"\n
 */
int ecAddEntryAlias(
  uint16_t slaveBusPosition,
  char    *entryIDString,
  char    *aliasIDString);

int ecAddEntryAliasByPath(
  char *entryPath,
  char *aliasIDString);

/** \brief Copy one EtherCAT entry to another in every real-time cycle.
 *
 * The destination must be an output entry or a simulation entry. If force is
 * zero, the entries must have identical data types. If force is nonzero, type
 * checking is bypassed and the smaller entry bit size determines the copy.
 *
 * \note Example:
 * "Cfg.EcAddEntryCyclicWrite(ec0.s1.entry01,ec0.s6.test07)"
 * "Cfg.EcAddEntryCyclicWrite(ec0.s1.entry01,ec0.s6.test07,1)"
 */
int ecAddEntryCyclicWrite(char *toEntryPath,
                          char *fromEntryPath,
                          int force);

/** \brief Report all configured cyclic EtherCAT entry writes.
 *
 * Prints the source, destination, copied bit count, and force setting for each
 * mapping.
 *
 * \note Example: "Cfg.EcReportEntryCyclicWrites()"
 */
int ecReportEntryCyclicWrites();

/** Return cyclic-write use flags for an EtherCAT entry value buffer.
 * Bit 0 means source/read and bit 1 means destination/write.
 */
int ecGetEntryCyclicWriteFlags(const void *data, int *copyBits);

/** \brief Adds an async SDO object.\n
*
* Adds a SDO object for SDO read and write during realtime.
*  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
*    slaveBusPosition = -1: Used to address the simulation slave. Only two
*                           entries are configured, "ZERO" with default
*                           value 0 and "ONE" with default value 1.\n
*    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
*  \param[in] index Index of process data object entry. Needs to be
*                           entered in hex format.\n
*  \param[in] subIndex Index of process data object sub entry.
*                           Needs to be entered in hex format.\n
*  \param[in] dataType DataType of ethercat data:\n
*                      U8:  Unsigned 8-bit\n
*                      S8:  Signed 8-bit\n
*                      U16: Unsigned 16-bit\n
*                      S16: Signed 16-bit\n
*                      U32: Unsigned 32-bit\n
*                      S32: Signed 32-bit\n
*                      U64: Unsigned 64-bit\n
*                      S64: Signed 64-bit\n
*                      F32: Real 32-bit\n
*                      F64: Double 64-bit\n
*
*  \param[in] idString Identification string used for addressing the
*                           entry.\n

* \return 0 if success or otherwise an error code.\n
*
* \note Example: Add an SDO for async reads and writes in runtime.\n
*  Setting the input 1 as HWE enable for an EL70xx stepper drive:\n
*  "Cfg.EcAddSdoAsync(3,0x8012,0x32,U8,hwenable)" //Command string to ecmcCmdParser.c\n
*/
int ecAddSdoAsync(
  uint16_t slaveBusPosition,
  uint16_t entryIndex,
  uint8_t  entrySubIndex,
  char    *datatype,
  char    *idString);

/** Configure a runtime byte-array SDO at one index/subindex before activation.
 * byteSize is the maximum upload and exact download size (1..1048576).
 * Exposes value, writevalue, bytes, readcmd, writecmd, busy and error parameters.
 */
/** Opt-in queue policy for an existing scalar async SDO alias. */
int ecAddStartupSdoU32SumCheck(int slave, int index1, int sub1, int index2, int sub2,
                               int maxEach, int maxSum);

int ecConfigureSdoQueue(int slavePosition, const char *name,
                        int writeOnValue, int preopOnly);

/** Configure startup SDO verification failure handling.
 *  0 (default) keeps the IOC running with motion/PLCs held.
 *  1 requests a controlled IOC exit with failure status.
 */
int ecSetSdoStartupFailureFatal(int enable);

int ecAddSdoAsyncArray(int slaveBusPosition, int index, int subIndex,
                       int byteSize, const char *idString);

/** \brief Adds a memory map object to access data directly from EtherCAT
 *   domain. This is the preferred syntax.\n
 *
 *  The start of the memory map is addressed by a previously configured
 *  EtherCAT entry and a size.
 *
 *  \param[in] ecPath   Identification string of the start EtherCAT
 *   *                  entry (example "ec0.s1.AI_1").\n
 *  \param[in] byteSize Size of memory map objects (size to access).\n
 *  \param[in] direction Data transfer direction..\n
 *    direction  = 1:  Output (from master).\n
 *    direction  = 2:  Input (to master).\n
 *  \param[in] dataType DataType of ethercat data:\n
 *                      U8:  Unsigned 8-bit\n
 *                      S8:  Signed 8-bit\n
 *                      U16: Unsigned 16-bit\n
 *                      S16: Signed 16-bit\n
 *                      U32: Unsigned 32-bit\n
 *                      S32: Signed 32-bit\n
 *                      U64: Unsigned 64-bit\n
 *                      S64: Signed 64-bit\n
 *                      F32: Real 32-bit\n
 *                      F64: Double 64-bit\n
 *
 *  \param[in] memMapIdString Identification string used for addressing the
 object.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Add an EtherCAT input memory map of size 200 bytes of type S32 starting at
 * entry "AI1" on slave 10 with name WAVEFORM.
 *
 * "Cfg.EcAddMemMapDT(ec0.s10.AI1,200,2,S32,ec0.s10.mm.WAVEFORM)" //Command string to ecmcCmdParser.c\n
 */
int ecAddMemMapDT(
  char  *ecPath,
  size_t byteSize,
  int    direction,
  char  *dataType,
  char  *memMapIDString);

/** \brief Adds a memory map object to access data directly from EtherCAT\n
 *   domain. Support for this syntax might be dropped in newer releases.\n
 *   Please use new syntax.\n
 *
 *  The start of the memory map is addressed by a previously configured
 *  EtherCAT entry and a size.
 *
 *  \param[in] startEntryBusPosition Position of the EtherCAT slave on the bus
 *                                   where the start entry is configured.\n
 *    startEntryBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] startEntryIDString I Identification string of the start EtherCAT
 *   *                           entry.\n
 *  \param[in] byteSize Size of memory map objects (size to access).\n
 *  \param[in] direction Data transfer direction..\n
 *    direction  = 1:  Output (from master).\n
 *    direction  = 2:  Input (to master).\n
 *
 *  \param[in] entryIDString Identification string used for addressing the
 *   object.\n
 *
 *  \return 0 if success or otherwise an error code.\n
 *
 *  \note Example: Add an EtherCAT input memory map of size 200 bytes starting at
 *  entry "AI1" on slave 10. Name the memory map WAVEFORM. Type
 *  argument is excluded.\n
 *  "Cfg.EcAddMemMap(10,AI1,200,2,ec0.mm.WAVEFORM)" //Command string to ecmcCmdParser.c\n
 */
int ecAddMemMap(
  uint16_t startEntryBusPosition,
  char    *startEntryIDString,
  size_t   byteSize,
  int      direction,
  char    *memMapIDString);

/** \brief Adds a data item object to access data directly from EtherCAT
 *   domain. This object type only support scalars (not arrays). For arrays
 *   see memmaps.\n
 *
 *  The start of the data item is addressed by a previously configured
 *  EtherCAT entry, byte-, bit-offset and data type.
 *
 *  \param[in] ecPath   Identification string of the start EtherCAT
 *   *                  entry (example "ec0.s1.AI_1").\n
 *  \param[in] entryByteOffset offset in bytes.\n
 *  \param[in] entryBitOffset  additional offset in bits
 *  \param[in] direction Data transfer direction..\n
 *    direction  = 1:  Output (from master).\n
 *    direction  = 2:  Input (to master).\n
 *  \param[in] dataType DataType of ethercat data:\n
 *                      B1:  1-bit\n
 *                      B2:  2-bits (lsb)\n
 *                      B3:  3-bits (lsb)\n
 *                      B4:  4-bits (lsb)\n
 *                      U8:  Unsigned 8-bit\n
 *                      S8:  Signed 8-bit\n
 *                      U16: Unsigned 16-bit\n
 *                      S16: Signed 16-bit\n
 *                      U32: Unsigned 32-bit\n
 *                      S32: Signed 32-bit\n
 *                      U64: Unsigned 64-bit\n
 *                      S64: Signed 64-bit\n
 *                      F32: Real 32-bit\n
 *                      F64: Double 64-bit\n
 *  \param[in] idString Identification string used for addressing the
 object. (\"ec<masterid>.s<slaveid>\" will be used as prefix)\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Add an EtherCAT input data item of type B1 with 0 bytes offset and 2 bits offset, starting at
 * entry "ec0.s2.byte09"\n
 * "Cfg.EcAddDataDT(ec0.s2.byte09,0,2,B1,a_bit)" //Command string to ecmcCmdParser.c\n
 */
int ecAddDataDT(
  char  *ecPath,
  size_t entryByteOffset,
  size_t entryBitOffset,
  int    direction,
  char  *dataType,
  char  *idString
  );

/** \brief Get index of a memmap object based on its name id string
 *
 *  \param[in] memMapIDString memmap name
 *  \param[out] index index of memmap corresponding to memMapIDString
 *
 *  \return 0 if success or otherwise an error code.\n
 *
 *  \note Example: Get memmap id.\n
 *  "EcGetMemMapId(ec0.s2.mm.CH1_ARRAY)" //Command string to ecmcCmdParser.c\n
 */
int ecGetMemMapId(char *memMapIDString,
                  int  *id);

/** \brief Configure slave DC clock.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n*
 *  \param[in] assignActivate A* Each added slave will be assigned an additional index which will be zero for
 *    the first successfully added slave and then incremented for each successful
 *    call to "Cfg.EcAddSlave()".\n
 *    assign active word. This information can be found
 *                           in the ESI slave description file. Needs to be
 *                           entered in hex format.\n
 *  \param[in] sync0Cycle Cycle time in ns.\n
 *  \param[in] sync0Shift Phase shift in ns.\n
 *  \param[in] sync1Cycle Cycle time in ns.\n
 *  \param[in] sync1Shift Not used.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Configure the DC clock of an EL5101 incremental encoder
 * input card: slaveBusPosition=1, assignActivate=0x320, sync0Cycle=1000000
 * (1kHz), sync0Shift=10, sync1Cycle=1000000 (1kHz).\n
 * "Cfg.EcSlaveConfigDC(1,0x320,1000000,10,1000000,0)" //Command string to
 * ecmcCmdParser.c\n
 */
int ecSlaveConfigDC(
  int      slaveBusPosition,
  uint16_t assignActivate,   /**< AssignActivate word. */
  uint32_t sync0Cycle,       /**< SYNC0 cycle time [ns]. */
  int32_t  sync0Shift,       /**< SYNC0 shift time [ns]. */
  uint32_t sync1Cycle,       /**< SYNC1 cycle time [ns]. */
  int32_t  sync1Shift /**< SYNC1 shift time [ns]. */);

/** Configure a terminal-specific correction to generic slave timing.
 * direction follows ec_direction_t: 1=output, 2=input. The event offset is a
 * signed correction relative to the SYNC event reported by 0x1C32/0x1C33.
 * cycleOffset is relative to the most recent endpoint event at or before the
 * exact application time: negative for input PDO age, positive for output
 * application lead. */
int ecSetSlaveTimingOverride(int slaveBusPosition,
                             int direction,
                             int32_t cycleOffset,
                             int32_t eventOffsetNs,
                             uint32_t uncertaintyNs);

/** Override endpoint timing source. direction: 1=output, 2=input;
 * source: 0=cycle-only, 1=SYNC0, 2=SYNC1. */
int ecSetSlaveTimingSource(int slaveBusPosition,
                           int direction,
                           int source);

/** Set the number of EtherCAT cycles between fresh endpoint values.
 * direction: 1=output, 2=input. updateDivisor must be at least one. */
int ecSetSlaveTimingUpdateDivisor(int slaveBusPosition,
                                  int direction,
                                  uint32_t updateDivisor);

/** Link a 32- or 64-bit input PDO entry containing an EtherCAT DC timestamp to
 * a slave timing endpoint. direction: 1=output, 2=input. */
int ecLinkSlaveTimingTimestamp(int slaveBusPosition,
                               int direction,
                               const char *entryId,
                               int bits,
                               int32_t correctionNs);

/** \brief Select EtherCAT reference clock.\n
 *
 *  \param[in] masterIndex Index of master, see command ecSetMaster().\n
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.
 *                              Note: the slave needs to be equipped
 *                              with a DC.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n*
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Select slave 3 as reference clock for master 0.\n
 * "Cfg.EcSelectReferenceDC(0,3)" //Command string to ecmcCmdParser.c\n
 */
int ecSelectReferenceDC(int masterIndex,
                        int slaveBusPosition);

/** \brief Adds a Service Data Object for writing.
 *
 * Adds a Service Data Object for writing to the sdo registers of EtherCAT
 * slaves. An sdo object will be added to the hardware configuration.
 * The writing will occur when the hardware configuration is applied.\n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in] sdoIndex Index of service data object. Needs to be
 *                           entered in hex format.\n
 *  \param[in] sdoSubIndex Sub index of service data object .
 *                           Needs to be entered in hex format.\n
 *  \param[in] value Value to write.\n
 *  \param[in] byteSize Byte count to write.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Write 1A (1000mA) to maximum current of the EL7037 stepper drive card
 * on slave position 2.\n
 * "Cfg.EcAddSdo(2,0x8010,0x1,1000,2)" //Command string to ecmcCmdParser.c\n
 */
int ecAddSdo(uint16_t slaveBusPosition,
             uint16_t sdoIndex,
             uint8_t  sdoSubIndex,
             uint32_t value,
             int      byteSize);

/** \brief Adds a Service Data Object for writing.
 *
 * Adds a Service Data Object for writing to the sdo registers of EtherCAT
 * slaves. An sdo object will be added to the hardware configuration.
 * The writing will occur when the hardware configuration is applied.\n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in] sdoIndex Index of service data object. Needs to be
 *                           entered in hex format.\n
 *  \param[in] sdoSubIndex Sub index of service data object .
 *                           Needs to be entered in hex format.\n
 *  \param[in] valueString Value to write.\n
 *  \param[in] dataType ecmc data type string.\n
 *                      U8:  Unsigned 8-bit\n
 *                      S8:  Signed 8-bit\n
 *                      U16: Unsigned 16-bit\n
 *                      S16: Signed 16-bit\n
 *                      U32: Unsigned 32-bit\n
 *                      S32: Signed 32-bit\n
 *                      U64: Unsigned 64-bit\n
 *                      S64: Signed 64-bit\n
 *                      F32: Real 32-bit\n
 *                      F64: Double 64-bit\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Write 1A (1000mA) to maximum current of the EL7037 stepper drive card
 * on slave position 2.\n
 * "Cfg.EcAddSdoDT(2,0x8010,0x1,1000.0,F64)" //Command string to ecmcCmdParser.c\n
 */
int ecAddSdoDT(uint16_t slavePosition,
               uint16_t sdoIndex,
               uint8_t  sdoSubIndex,
               char    *valueString,
               char    *datatype);

/** \brief Adds a Service Data Object for writing.
 *
 * Adds a Service Data Object for writing to the sdo registers of EtherCAT
 * slaves. An sdo object will be added to the hardware configuration.
 * The writing will occur when the hardware configuration is applied.\n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in] sdoIndex Index of service data object. Needs to be
 *                           entered in hex format.\n
 *  \param[in] valueBuffer Values to be written as hex string, each byte separted with space.\n
 *  \param[in] byteSize Byte count to write.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Write a hex string of data to slave position 2.\n
 * "Cfg.EcAddSdoComplete(2,0x8010,0A FF CA 01 25 F1,6)" //Command string to ecmcCmdParser.c\n
 */
int ecAddSdoComplete(uint16_t    slaveBusPosition,
                     uint16_t    sdoIndex,
                     const char *valueBuffer,
                     int         byteSize);

/** \brief Adds a Service Data Object for writing.
 *
 * Adds a Service Data Object for writing to the sdo registers of EtherCAT
 * slaves. An sdo object will be added to the hardware configuration.
 * The writing will occur when the hardware configuration is applied.\n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in] sdoIndex Index of service data object. Needs to be
 *                           entered in hex format.\n
 *  \param[in] sdoSubIndex Sub index of service data object. Needs to be
 *                         entered in hex format.\n
 *  \param[in] valueBuffer Values to be written as hex string, each byte separted with space.\n
 *  \param[in] byteSize Byte count to write.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Write a hex string of data to slave position 2.\n
 * "Cfg.EcAddSdoBuffer(2,0x8010,0x1,0A FF CA 01 25 F1,6)" //Command string to ecmcCmdParser.c\n
 */
int ecAddSdoBuffer(uint16_t    slavePosition,
                   uint16_t    sdoIndex,
                   uint8_t     sdoSubIndex,
                   const char *valueBuffer,
                   int         byteSize);

/** \brief Write to a Service Data Object.
 *
 * Writing will occur directly when the command is issued.\n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in] sdoIndex Index of service data object. Needs to be
 *                           entered in hex format.\n
 *  \param[in] sdoSubIndex Sub index of service data object .
 *                           Needs to be entered in hex format.\n
 *  \param[in] value Value to write.\n
 *  \param[in] byteSize Byte count to write.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Write 1A (1000mA) to maximum current of the EL7037 stepper drive card
 * on slave position 2.\n
 * "Cfg.EcWriteSdo(2,0x8010,0x1,1000,2)" //Command string to ecmcCmdParser.c\n
 */
int ecWriteSdo(uint16_t slavePosition,
               uint16_t sdoIndex,
               uint8_t  sdoSubIndex,
               uint32_t value,
               int      byteSize);

/** \brief Allow domain to be offline
 *
 *  \param[in] allow 0 == do not allow (default), 1 == allow
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Allow current domain to be offline.
 * "Cfg.EcSetDomainAllowOffline(1)" //Command string to ecmcCmdParser.c\n
 */
int ecSetDomAllowOffline(int allow);

/** \brief Allow master to be offline
 *
 *  \param[in] allow 0 == do not allow (default), 1 == allow
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Allow master to be offline.
 * "Cfg.EcSetAllowOffline(1)" //Command string to ecmcCmdParser.c\n
 */
int ecSetEcAllowOffline(int allow);

/** \brief Add domain
 *
 *  \param[in] rate execute domain in this rate (cycles)
 *  \param[in] offset offset cycles
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Add a domain that executes every 10:th cycles with an offset off 1 cycle:
 * "Cfg.EcAddDomain(10,1)" //Command string to ecmcCmdParser.c\n
 */
int ecAddDomain(int rateCycles,
                int offsetCycles);

/** \brief Write to a Service Data Object.
 *
 * Note: same  as "ecWriteSdo(uint16_t slavePposition,uint16_t sdoIndex,uint8_t sdoSubIndex,
 * uint32_t value,int byteSize)" but without subindex. Complete SDO access will be used.
 *
 */
/*int ecWriteSdoComplete(uint16_t slavePosition,
                       uint16_t sdoIndex,
                       uint32_t value,
                       int      byteSize);*/

/** \brief Read a Service Data Object.
 *
 * Read will occur directly when the command is issued.\n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in] sdoIndex Index of service data object. Needs to be
 *                           entered in hex format.\n
 *  \param[in] sdoSubIndex Sub index of service data object .
 *                           Needs to be entered in hex format.\n
 *  \param[in] byteSize Byte count to read.\n
 *  \param[out] data      Read data.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Read maximum current setting of the EL7037 stepper drive card
 * on slave position 2.\n
 * "Cfg.EcReadSdo(2,0x8010,0x1,2)" //Command string to ecmcCmdParser.c\n
 */
int ecReadSdo(uint16_t  slavePosition,
              uint16_t  sdoIndex,
              uint8_t   sdoSubIndex,
              int       byteSize,
              uint32_t *value);

/** \brief Verify a Service Data Object.
 *
 * Read will occur directly when the command is issued.\n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in] sdoIndex Index of service data object. Needs to be
 *                           entered in hex format.\n
 *  \param[in] sdoSubIndex Sub index of service data object .
 *                           Needs to be entered in hex format.\n
 *  \param[in] byteSize Byte count to read.\n
 *  \param[in] verValue      Expected value of SDO.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave, in the ESI slave description file or by using the etherlab
 * (www.etherlab.org) ethercat tool.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Verify maximum current setting of the EL7037 stepper drive card
 * on slave position 2 is set to 1000mA.\n
 * "Cfg.EcVerifySdo(2,0x8010,0x1,1000,2)" //Command string to ecmcCmdParser.c\n
 */
int ecVerifySdo(uint16_t slavePosition,
                uint16_t sdoIndex,
                uint8_t  sdoSubIndex,
                uint32_t verValue,
                int      byteSize);

/** \brief Read SoE \n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in]  slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in]  driveNo   SoE drive number.\n
 *  \param[in]  idn       SoE IDN.\n
 *  \param[in]  byteSize  Byte count to read.\n
 *  \param[out] value     Pointer to read data.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Read data for drive 0
 * on slave position 2.\n
 * "Cfg.EcReadSoE(2,0,0x1000,2)" //Command string to ecmcCmdParser.c\n
 */
int ecReadSoE(uint16_t slavePosition,  /**< Slave position. */
              uint8_t  driveNo,  /**< Drive number. */
              uint16_t idn,  /**< SoE IDN (see ecrt_slave_config_idn()). */
              size_t   byteSize,  /**< Size of data to write. */
              uint8_t *value  /**< Pointer to data to write. */
              );

/** \brief Write SoE \n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in]  slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in]  driveNo   SoE drive number.\n
 *  \param[in]  idn       SoE IDN.\n
 *  \param[in]  byteSize  Byte count to write.\n
 *  \param[out] value     Pointer to data to write.\n
 *
 * \note All configuration data can be found in the documentation of
 * the slave\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Read data for drive 0
 * on slave position 2.\n
 * "Cfg.EcWriteSoE(2,0,0x1000,2)" //Command string to ecmcCmdParser.c\n
 */
int ecWriteSoE(uint16_t slavePosition,  /**< Slave position. */
               uint8_t  driveNo,  /**< Drive number. */
               uint16_t idn,  /**< SoE IDN (see ecrt_slave_config_idn()). */
               size_t   byteSize,  /**< Size of data to write. */
               uint8_t *value  /**< Pointer to data to write. */
               );

/** \brief Configure Slave watch dog.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.
 *                              Note: the slave needs to be equipped
 *                              with a DC.\n
 *    slaveBusPosition = 0..65535: Addressing of EtherCAT slaves.\n
 *  \param[in] watchdogDivider  Number of 40 ns intervals. Used as a
 *                              base unit for all slave watchdogs. If set
 *                              to zero, the value is not written, so the
 *                              default is used.\n
 *  \param[in] watchdogIntervals Number of base intervals for process
 *                              data watchdog. If set to zero, the value
 *                              is not written, so the default is used.\n
 *
 * \note Example: Set watchdog times to 100,100 for slave at busposition 1.\n
 * "Cfg.EcSlaveConfigWatchDog(1,100,100)" //Command string to ecmcCmdParser.c\n
 *
 * \return 0 if success or otherwise an error code.\n
 */
int ecSlaveConfigWatchDog(int slaveBusPosition,
                          int watchdogDivider,
                          int watchdogIntervals);

/** \brief Apply hardware configuration to master.\n
 *
 * This command needs to be executed before entering runtime.\n
 *
 * \note This command can only be used in configuration mode.\n
 *
 *  \param[in] masterIndex Index of master, see command ecSetMaster().\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Apply hardware configuration to master 0 (/dev/EtherCAT0).\n
 * "Cfg.EcApplyConfig(0)" //Command string to ecmcCmdParser.c\n
 */
int ecApplyConfig(int masterIndex);

/** \brief Writes a value to an EtherCAT entry.\n
  *
  *  \param[in] slaveIndex Index of order of added slave (not bus position),
  *                        see command EcAddSlave()).\n
  *  \param[in] entryIndex Index of order of added entry (within slave).
  *  \param[in] value Value to be written.\n
  *
  * \note the slaveIndex and entryIndex can be read with the commands
  * readEcSlaveIndex() and readEcEntryIndexIDString().\n
  *
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Write a 0 to the 2:nd added entry (entryIndex=1) in the 4:th
  * added slave (slaveIndex=3).\n
  *  "WriteEcEntry(3,1,0)" //Command string to ecmcCmdParser.c\n
  */
int writeEcEntry(int      slaveIndex,
                 int      entryIndex,
                 uint64_t value);

/** \brief Writes a value to an EtherCAT entry addressed by slaveBusPosition
 * and entryIdString.\n
  *
  *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
  *    slaveBusPosition = -1: Used to address the simulation slave. Only two
  *                           entries are configured, "ZERO" with default
  *                           value 0 and "ONE" with default value 1.\n
  *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
  *  \param[in] entryIdString String for addressing purpose (see command
  *                      "Cfg.EcAddEntryComplete() for more information").\n
  *  \param[in] value Value to be written.\n
  *
  * Note: This command should not be used when realtime performance is needed
  * (also see "WriteECEntry()" command).\n
  *
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Write a 1 to a digital output configured as "OUTPUT_0" on slave 1\n
  *  "Cfg.WriteEcEntryIDString(1,OUTPUT_1,1)" //Command string to ecmcCmdParser.c\n
  */
int writeEcEntryIDString(int      slaveBusPosition,
                         char    *entryIdString,
                         uint64_t value);

/** \brief Writes a value to an EtherCAT entry addressed by an ethercat path
 * .\n
  *
  *  \param[in] ecPath Path of the ethercat entry (ec<mid>.s<sid>.<entry name>)
  *                    or the name of a global simulation entry.\n
  *  \param[in] value Value to be written.\n
  *
  * Note: This function writes the supplied integer as raw entry bits. The
  * datatype-aware command interface uses writeEcEntryEcPathTyped().
  * This function should not be used when realtime performance is needed
  * (also see "WriteECEntry()" command).\n
  *
  * \return 0 if success or otherwise an error code.\n
  *
  */
int writeEcEntryEcPath(char *ecPath,
                       uint64_t value);

/** \brief Writes a textual value to an EtherCAT entry addressed by an
 * EtherCAT path, converting it according to the configured entry datatype.
 *
 * Floating-point entries accept decimal or scientific notation. Signed and
 * unsigned integer entries are parsed without passing through a double, so
 * 64-bit integer values retain their precision.
 *
 * This function backs the Cfg.WriteEcEntryEcPath(ecPath,value) command.
 * For example, Cfg.WriteEcEntryEcPath(ec0.s1.OUTPUT_1,1) writes an integer,
 * while Cfg.WriteEcEntryEcPath(ec0.s1.ANALOG_OUTPUT,2000.0) writes an F32/F64
 * value when ANALOG_OUTPUT is configured with a floating-point datatype.
 */
int writeEcEntryEcPathTyped(char *ecPath,
                            char *value);

/** \brief Read a value from an EtherCAT entry.\n
  *
  *  \param[in] slaveIndex Index of order of added slave (not bus position),
  *                        see command EcAddSlave()).\n
  *  \param[in] entryIndex Index of order of added entry (within slave).
  *  \param[out] value Read value (result).\n
  *
  * \note the slaveIndex and entryIndex can be read with the commands
  * readEcSlaveIndex() and readEcEntryIndexIDString().\n
  *
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Read the 2:nd added entry (entryIndex=1) in the 4:th added
  * slave (slaveIndex=3).\n
  * "ReadEcEntry(3,1)" //Command string to ecmcCmdParser.c\n
  */
int readEcEntry(int       slaveIndex,
                int       entryIndex,
                uint64_t *value);

/** \brief Read a value from an EtherCAT entry addressed by slaveBusPosition
 *   and entryIdString.\n
  *
  *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
  *    slaveBusPosition = -1: Used to address the simulation slave. Only two
  *                           entries are configured, "ZERO" with default
  *                           value 0 and "ONE" with default value 1.\n
  *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
  *  \param[in] entryIdString String for addressing purpose (see command
  *                      "Cfg.EcAddEntryComplete() for more information").\n
  *  \param[out] value Read value (result).\n
  *
  * Note: This command should not be used when realtime performance is needed
  * (also see "WriteECEntry()" command).\n
  *
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Read a digital input configured as "INPUT_0" on slave 1\n
  *  "ReadEcEntryIDString(1,INPUT_0)" //Command string to ecmcCmdParser.c\n
  *
  * \note Example: Read a global simulation entry called "SIM_IN".\n
  *  "ReadEcEntryIDString(SIM_IN)" //Command string to ecmcCmdParser.c\n
  */
int readEcEntryIDString(int       slavePosition,
                        char     *entryIDString,
                        uint64_t *value);

/** \brief Read the object Index of an entry addressed by slaveBusPosition
 *   and entryIdString.\n
  *
  * The first entry added in a slave will receive index 0, then for each added
  * entry, its index will be incremented by one. This index will be returned by
  * this function. This index is needed to address a certain slave with the
  * commands readEcEntry() and writeEcEntry() (for use in realtime, since
  * these functions address the slave and entry arrays directly via indices).\n
  *
  * \note This is not the same as the entryIndex in EcAddEntryComplete().\n
  *
  * \todo Change confusing naming of this function. entryIndex and index of entry is
  * easily confused.\n
  *
  *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
  *    slaveBusPosition = -1: Used to address the simulation slave. Only two
  *                           entries are configured, "ZERO" with default
  *                           value 0 and "ONE" with default value 1.\n
  *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
  *  \param[in] entryIdString String for addressing purpose (see command
  *                      "Cfg.EcAddEntryComplete() for more information").\n
  *  \param[out] value Entry index (the order is was added).\n
  *
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Read a the index of an entry configured as "INPUT_0" on slave 1\n
  *  "ReadEcEntryIndexIDString(1,INPUT_0)" //Command string to ecmcCmdParser.c\n
  */
int readEcEntryIndexIDString(int   slavePosition,
                             char *entryIDString,
                             int  *value);

/** \brief Read the object Index of an slave addressed by slaveBusPosition.\n
  *
  * The first slave added in will receive index 0, then for each added
  * slave, its index will be incremented by one. This index will be returned by
  * this function. This index is needed to address a certain slave with the
  * commands readEcEntry() and writeEcEntry() (for use in realtime, since
  * these functions address the slave and entry arrays directly via indices).\n
  *
  * \note slaveIndex and slaveBusPosition is not the same.\n
  *
  *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
  *    slaveBusPosition = -1: Used to address the simulation slave. Only two
  *                           entries are configured, "ZERO" with default
  *                           value 0 and "ONE" with default value 1.\n
  *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
  *
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Read the slave index of the slave with bus position 5.\n
  *  "ReadEcSlaveIndex(5)" //Command string to ecmcCmdParser.c\n
  */
int readEcSlaveIndex(int  slavePosition,
                     int *value);


/** \brief Read EtherCAT memory map object.
 *
 * Fast access of EtherCAT data from EPICS records is possible by linking an
 * EtherCAT memory map to an ASYN parameter. The memory map objects is most
 * useful for acquire arrays of data (waveforms).This function is called by
 * the iocsh command"ecmcAsynPortDriverAddParameter()". For more information
 * see documentation of ecmcAsynPortDriverAddParameter(), ecAddMemMap(),
 * readEcMemMap() and ecSetEntryUpdateInRealtime().\n
 *
 *  \param[in] memMapIDString String for addressing ethercat entry:\n
 *             ec.mm.<memory map id>
 *  \param[out] *data Output data buffer.\n*
 *  \param[in]  bytesToRead Output data buffer size.\n*
 *  \param[out] bytesRead Bytes read.\n*
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: memMapIDString for an memory map called "AI_1_ARRAY":
 * "ec.mm.AI_1_ARRAY".\n
 * \note There's no ascii command in ecmcCmdParser.c for this method.\n
 */
int readEcMemMap(const char *memMapIDString,
                 uint8_t    *data,
                 size_t      bytesToRead,
                 size_t     *bytesRead);

/** \brief Set update in realtime bit for an entry
 *
 * If set to zero the entry will not be updated during realtime operation.\n
 * Useful when accessing data with memory maps instead covering many entries
 * like oversampling arrays (it's then unnecessary to update each entry in
 * array).\n
 *
 *  \param[in] slavePosition Position of the EtherCAT slave on the bus.\n
 *    slavePosition = -1: Used to address the simulation slave. Only two
 *                           entries are configured, "ZERO" with default
 *                           value 0 and "ONE" with default value 1.\n
 *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] entryIdString String for addressing purpose (see command
 *                      "Cfg.EcAddEntryComplete() for more information").\n
 *  \param[in] updateInRealtime 1 for update of entry data in realtime and
 *                      0 not to update data in realtime.\n
 * \note Example: Disable update of value in realtime for entry with name "AI_1" on
 * bus position 5.\n
 *  "Cfg.EcSetEntryUpdateInRealtime(5,AI_1,0)" //Command string to ecmcCmdParser.c\n
 */
int ecSetEntryUpdateInRealtime(
  uint16_t slavePosition,
  char    *entryIDString,
  int      updateInRealtime);

/** \brief Enable EtherCAT bus diagnostics.\n
  *
  * Diagnostics are made at three different levels:\n
  * 1. Slave level.\n
  * 2. Domain level.\n
  * 3. Master level.\n
  *
  * All three levels of diagnostics are enabled or disabled with this command.
  * If the diagnostics are enabled the motion axes are interlocked if any of
  * the above levels report issues. If the diagnostics are disabled the motion
  * axes are not interlocked even if there's alarms on the EtherCAT bus.\n
  *
  * \param[in] enable Enable diagnostics.\n
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Enable EtherCAT diagnostics.\n
  *  "Cfg.EcSetDiagnostics(1)" //Command string to ecmcCmdParser.c\n
  */
int ecSetDiagnostics(int enable);

/** \brief Globally enable EtherCAT startup port-wiring checks.\n
  *
  * This master switch is enabled by default. Disabling it suppresses all
  * per-slave checks without changing their individual enable state.
  *
  * \param[in] enable Zero disables all checks; nonzero enables configured
  * per-slave checks.\n
  * \return 0 if successful.\n
  *
  * \note Example: Disable all startup port-wiring checks.\n
  *  "Cfg.EcSetPortWiringCheckEnable(0)" //Command string to ecmcCmdParser.c\n
  */
int ecSetPortWiringCheckEnable(int enable);

/** \brief Enable the startup check for reversed EtherCAT wiring on a slave.\n
  *
  * The warning-only check is disabled by default and runs after the master
  * scan completes. Hardware snippets enable it for devices with a known IN/OUT
  * port layout.
  *
  * \param[in] slaveBusPosition EtherCAT bus position.\n
  * \param[in] enable Zero disables the check; any nonzero value enables it.\n
  * \return 0 if successful.\n
  *
  * \note Example: Enable the startup wiring check for slave 3.\n
  *  "Cfg.EcSetSlavePortWiringCheckEnable(3,1)" //Command string to ecmcCmdParser.c\n
  */
int ecSetSlavePortWiringCheckEnable(int slaveBusPosition, int enable);

/** \brief Set allowed bus cycles in row of none complete domain
 * data transfer.\n
 *
 * Allows a certain number of bus cycles of non-complete domain data
 * transfer before alarming.\n
 *
 *  \note Normally the application is correct configured all domain data
 *  transfers should be complete. This command should therefor only be
 *  used for testing purpose when the final configuration is not yet made.\n
  *
  * \param[in] cycles Number of cycles.\n
  *
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Set the allowd bus cycles of non complete domain data to
  * 10.\n
  *  "Cfg.EcSetDomainFailedCyclesLimit(10)" //Command string to ecmcCmdParser.c\n
  */
int ecSetDomainFailedCyclesLimit(int cycles);

/** \brief Reset error on all EtherCat objects.\n
 *
 * Resets error on the following object types:\n
 * 1. ecmcEc().\n
 * 2. ecmcEcSlave().\n
 * 3. ecmcEcSyncManager().\n
 * 4. ecmcEcPdo().\n
 * 5. ecmcEcSDO().\n
 * 6. ecmcEcEntry().\n
 *
  * \return 0 if success or otherwise an error code.\n
  *
  * \note Example: Reset EtherCAT errors.\n
  *  "Cfg.EcResetError()" //Command string to ecmcCmdParser.c\n
  */
int ecResetError();

/** \brief Enable diagnostic printouts from EtherCAT objects.\n
 *
 * Enables/Disables diagnostic printouts from:
 * 1. ecmcEc().\n
 * 2. ecmcEcSlave().\n
 * 3. ecmcEcSyncManager().\n
 * 4. ecmcEcPdo().\n
 * 5. ecmcEcSDO().\n
 * 6. ecmcEcEntry().\n
 *
 * \param[in] enable Enable diagnostic printouts.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Enable EtherCAT related diagnostic printouts.\n
 *  "Cfg.EcEnablePrintouts(1)" //Command string to ecmcCmdParser.c\n
 */
int ecEnablePrintouts(int value);

/** \brief Delay ethercat OK status for a time
 *
 * This can be useful to allow extra time for DC clocks to synchronize or\n
 * for slave that do not report correct data directly when entering OP.\n
 *
 *
 * \param[in] milliseconds Delay time for ecOK status at startup (after slaves in OP).\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Delay ethercat OK for 2000ms at startup
 *  "Cfg.EcSetDelayECOkAtStartup(2000)" //Command string to ecmcCmdParser.c\n
 */
int ecSetDelayECOkAtStartup(int milliseconds);

/** \brief Prints all hardware connected to selected master.\n
 *
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example:
 *  "EcPrintAllHardware()" //Command string to ecmcCmdParser.c\n
 */
int ecPrintAllHardware();

/** \brief Prints hardware configuration for a selected slave.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example:Print hardware configuration for slave 1
 *  "EcPrintSlaveConfig(1)" //Command string to ecmcCmdParser.c\n
 */
int ecPrintSlaveConfig(int slaveIndex);

/** Print the resolved software timing from an input slave endpoint to an
 * output slave endpoint. */
int ecPrintControlTiming(int inputSlaveBusPosition,
                         int outputSlaveBusPosition);

/** \brief Links an EtherCAT entry to the ethecat master object for hardware
 *   status output\n
 *
 *  The output will be high when the EtherCAT master is without error code and
 *  otherwise zero.
 *
 *  \param[in] slaveIndex Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = -1: Used to address the simulation slave. Only two
 *                     entries are configured, "ZERO" with default
 *                     value 0 and "ONE" with default value 1.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] entryIdString String for addressing purpose (see command
 *                      "Cfg.EcAddEntryComplete() for more information").\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 *  \note Example 1: Link an EtherCAT entry configured as "OUTPUT_0" in slave 1 as
 *  status output for ethercat master.\n
 *   "Cfg.LinkEcEntryToEcStatusOutput(1,OUTPUT_0)" //Command string to ecmcCmdParser.c\n
 */
int linkEcEntryToEcStatusOutput(int   slaveIndex,
                                char *entryIDString);

/** \brief Verify slave at position
 *
 *  The command verifies that the actual slave at a certain position\
 *  have the correct alias, position, vendor id, product code and revision number.\n
 *  Check of slave revision number will be skipped if set to 0.\n
 *
 *  \param[in] alias Alias of slave. Set to zero to disable.\n
 *  \param[in] slaveIn Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] vendorId Identification value for slave vendor.\n
 *    vendorId = 0x2: Beckhoff.\n
 *    vendorId = 0x48554B: Kendrion Kuhnke Automation GmbH.\n
 *  \param productCode Product identification code.\n
 *    productCode=0x13ed3052: EL5101 incremental encoder input.\n
 *  \param revisionNum Product revision number. The revision number of the\n
 *    actual slave needs to equal or newer than that of the configuration.\n
 *    if revisionNum==0 then this function will not check revisionNum of \n
*     the slave.
 *    revisionNum=0x04000000: EL5101 incremental encoder input.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Verify that slave 3 is an EL5101 with a revision >= 0x04000000\n
 *   "Cfg.EcSlaveVerify(0,3,0x2,0x13ed3052,0x04000000)" //Command string to ecmcCmdParser.c\n
 * \note Example: Verify that slave 3 matches one of two product codes with a common revision\n
 *   "Cfg.EcSlaveVerify(0,3,0x2,0x13ed3052|0x13ee3052,0x04000000)" //Command string to ecmcCmdParser.c\n
 * \note Example: Verify that slave 3 matches one of two product/revision rules\n
 *   "Cfg.EcSlaveVerify(0,3,0x2,0x13ed3052:0x04000000|0x13ee3052:0x05000000)" //Command string to ecmcCmdParser.c\n
 */
int ecVerifySlave(uint16_t alias,  /**< Slave alias. */
                  uint16_t slavePos,   /**< Slave position. */
                  uint32_t vendorId,   /**< Expected vendor ID. */
                  uint32_t productCode,  /**< Expected product code. */
                  uint32_t revisionNum /**< Revision number*/);

int ecVerifySlaveProducts(uint16_t alias,  /**< Slave alias. */
                          uint16_t slavePos,   /**< Slave position. */
                          uint32_t vendorId,   /**< Expected vendor ID. */
                          const ecmcEcSlaveVerifyProduct *products,
                          int productCount);

/** \brief Read vendor id of selected ethercat slave
 *
 *  \param[in] alias Alias of slave. Set to zero to disable.\n
 *  \param[in] slaveIn Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[out] result Vendor id.\n
 *
 * \return 0 if success or otherwise an error code.\n *
 *
 * \note Example: Read vendor id of slave 3:\n
 *   "EcGetSlaveVendorId(0,3)" //Command string to ecmcCmdParser.c\n
 */
int ecGetSlaveVendorId(uint16_t  alias, /**< Slave alias. */
                       uint16_t  slavePos,  /**< Slave position. */
                       uint32_t *result);

/** \brief Read product code of selected ethercat slave
 *
 *  \param[in] alias Alias of slave. Set to zero to disable.\n
 *  \param[in] slaveIn Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[out] result Product code.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Product Code of slave 3:\n
 *   "EcGetSlaveProductCode(0,3)" //Command string to ecmcCmdParser.c\n
 */
int ecGetSlaveProductCode(uint16_t  alias, /**< Slave alias. */
                          uint16_t  slavePos,  /**< Slave position. */
                          uint32_t *result);

/** \brief revision number id of selected ethercat slave
 *
 *  \param[in] alias Alias of slave. Set to zero to disable.\n
 *  \param[in] slaveIn Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[out] result Revision number.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Read revision number of slave 3:\n
 *   "EcGetSlaveRevisionNum(0,3)" //Command string to ecmcCmdParser.c\n
 */
int ecGetSlaveRevisionNum(uint16_t  alias, /**< Slave alias. */
                          uint16_t  slavePos,  /**< Slave position. */
                          uint32_t *result);

/** \brief Read serial number of selected ethercat slave
 *
 *  \param[in] alias Alias of slave. Set to zero to disable.\n
 *  \param[in] slaveIn Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[out] result Serial number.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Read serial number of slave 3:\n
 *   "EcGetSlaveSerialNum(0,3)" //Command string to ecmcCmdParser.c\n
 */
int ecGetSlaveSerialNum(uint16_t  alias, /**< Slave alias. */
                        uint16_t  slavePos,  /**< Slave position. */
                        uint32_t *result);

/** \brief Check whether EtherLab discovered SDOs for a slave.
 *
 * Intended for conservatively gating optional startup SDO reads. A result of
 * 1 means at least one SDO was discovered; 0 means none were discovered. This
 * is not an authoritative CoE mailbox capability check: a CoE slave without
 * SDO-info enumeration can also return 0.
 *
 * \param[in] alias Alias of slave. Set to zero to disable.
 * \param[in] slavePos Position of the EtherCAT slave on the bus.
 * \param[out] result 1 when SDO reads appear supported, otherwise 0.
 * \return 0 on success or otherwise an error code.
 * \note Command example: "Cfg.EcGetSlaveSdoReadSupport(3)"
 */
int ecGetSlaveSdoReadSupport(uint16_t alias,
                             uint16_t slavePos,
                             uint32_t *result);

/** \brief Set bit that slave needs SDO settings
 *
 *  This slave needs SDO settings i.e. if a drive, then current must be set.\n
 *  If "Cfg.EcSetSlaveSDOSettingsDone()" has not been set at validation of\n
 *  the slave then the ioc will not start.\n
 *  General workflow:
 *  1. ecmccfg.addSlave.cmd hw snippet calls "Cfg.EcSetSlaveNeedSDOSettings()" 
 *     if needed for a slave (typically drive slaves)
 *  2. ecmccomp.applyComponent,cmd (or ecmccfg configureSlave.cmd, applySlaveConfig.cmd)
 *     calls "Cfg.EcSetSlaveSDOSettingsDone()" to tell ecmc that cfg have been
 *     performed, for ecmccomp this is performed for each channel (if needed).
 *  3. Vaildation that Cfg.EcSetSlaveSDOSettingsDone() has been executed for
 *     the slaves and channels that previously have been defined by 
 *     "Cfg.EcSetSlaveNeedSDOSettings()". If the SDO settings have not been 
 *     performed then ecmc will exit before going to realtime (before iocInit)
 *
 *  The functionallity can be disabled or enabled by the command
 *  "Cfg.EcSetSlaveEnableSDOCheck()". The check is default enabled for all slaves
 *  that have been linked to a motion axis.
 * 
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] channel channel id (starting at 1)
 *  \param[in] need Slave needs SDO setting (default 0)
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Set that slave 3 need SDO settings:\n
 *   "Cfg.EcSetSlaveNeedSDOSettings(3,1,1)" //Command string to ecmcCmdParser.c\n
 */
int ecSetSlaveNeedSDOSettings(int slaveBusPosition, int channel, int need);

/** \brief Set bit that all SDOs has been set for this slave\n
 *
 *  After SDOs have been set this function should be called to tell ecmc that.\n
 *  Important SDOs have been set.\n
*  General workflow:
 *  1. ecmccfg.addSlave.cmd hw snippet calls "Cfg.EcSetSlaveNeedSDOSettings()" 
 *     if needed for a slave (typically drive slaves)
 *  2. ecmccomp.applyComponent,cmd (or ecmccfg configureSlave.cmd, applySlaveConfig.cmd)
 *     calls "Cfg.EcSetSlaveSDOSettingsDone()" to tell ecmc that cfg have been
 *     performed, for ecmccomp this is performed for each channel (if needed).
 *  3. Vaildation that Cfg.EcSetSlaveSDOSettingsDone() has been executed for
 *     the slaves and channels that previously have been defined by 
 *     "Cfg.EcSetSlaveNeedSDOSettings()". If the SDO settings have not been 
 *     performed then ecmc will exit before going to realtime (before iocInit)
 *
 *  The functionallity can be disabled or enabled by the command
 *  "Cfg.EcSetSlaveEnableSDOCheck()". The check is default enabled for all slaves
 *  that have been linked to a motion axis.
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] channel channel id (starting at 1)
 *  \param[in] done SDO setting done (default 0)
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Set that importantt SDO settings for slave 3 has been performed:\n
 *   "Cfg.EcSetSlaveSDOSettingsDone(3,1,1)" //Command string to ecmcCmdParser.c\n
 */
int ecSetSlaveSDOSettingsDone(int slaveBusPosition, int channel, int done);

/** \brief Enable SDO setting check for a slave\n
 *  SDO setting check is defualt true for slaves linked to a motion axis.
 *  For other slaves this command can be used to endforce a check.  
 *  Also see ecSetSlaveNeedSDOSettings and ecSetSlaveSDOSettingsDone.
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveIndex = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] enable Enable check (default 0)
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Enable SDO check for slave 3:\n
 *   "Cfg.EcSetSlaveEnableSDOCheck(3,1)" //Command string to ecmcCmdParser.c\n
 */
int ecSetSlaveEnableSDOCheck(int slaveBusPosition, int enable);

/** \brief Use CLOCK_REALTIME
 *
 *  Ecmc will as default use CLOCK_MONOTONIC as clock source both for\n
 *  the RT loop and the ethercat bus.
 *
 *  \param[in]  useClkRT Select clock
 *    useClkRT = 0: Use CLOCK_MONOTONIC.\n
 *    useClkRT = 1: Use CLOCK_REALTIME.\n
 *
 * \return 0 if success or otherwise an error code.\n
 *
 * \note Example: Use CLOCK_REALTIME:\n
 *   "Cfg.EcUseClockRealtime(1)" //Command string to ecmcCmdParser.c\n
 */
int ecUseClockRealtime(int useClkRT);

/** \brief Adds an EtherCAT simulation entry.\n
 *
 *  \param[in] slaveBusPosition Position of the EtherCAT slave on the bus.\n
 *    slaveBusPosition = -1: Used to address the simulation slave. Only two
 *                           entries are configured, "ZERO" with default
 *                           value 0 and "ONE" with default value 1.\n
 *    slaveBusPosition = 0..65535: Addressing of normal EtherCAT slaves.\n
 *  \param[in] entryIDString Identification string used for addressing the
 *  \param[in] dataType DataType of ethercat data:\n
 *                      B1:  1-bit\n
 *                      B2:  2-bits (lsb)\n
 *                      B3:  3-bits (lsb)\n
 *                      B4:  4-bits (lsb)\n
 *                      U8:  Unsigned 8-bit\n
 *                      S8:  Signed 8-bit\n
 *                      U16: Unsigned 16-bit\n
 *                      S16: Signed 16-bit\n
 *                      U32: Unsigned 32-bit\n
 *                      S32: Signed 32-bit\n
 *                      U64: Unsigned 64-bit\n
 *                      S64: Signed 64-bit\n
 *                      F32: Real 32-bit\n
 *                      F64: Double 64-bit\n
 *
 *
 *  \param[in] updateInRT    value\n
 *
 * \note Example: Add an EtherCAT simulation entry called "TEST" for slave 7.\n
 * "Cfg.EcAddSimEntry(7,TEST,U16,0)"
 *
 * \note Example: Add a global simulation entry called "TEST". This entry can
 * be addressed by name without the ec<master>.s<slave>. prefix.\n
 * "Cfg.EcAddSimEntry(TEST,U16,0)"
 */
int ecAddSimEntry(
  int position,  char *entryIDString, char *datatype, uint64_t value);

int ecAddSimEntryGlobal(char *entryIDString, char *datatype, uint64_t value);

# ifdef __cplusplus
}
# endif  // ifdef __cplusplus

#endif  /* ECMC_ETHERCAT_H_ */
