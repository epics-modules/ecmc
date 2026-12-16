/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution.
*
*  ecmcCmdParser.c
*
*  Created on: Jan 10, 2019
*      Author: anderssandstrom
*
\*************************************************************************/

/**\file
 * \ingroup ecmc
 * Command parser for ECMC motion control
 */

#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdio.h>
#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <limits.h>
#include <string.h>
#include <math.h>
#include "ecmcCmdParser.h"
#include "ecmcOctetIF.h"
#include "ecmcMainThread.h"
#include "ecmcMotionSequence.h"
#include "ecmcErrorsList.h"
#include "ecmcMotion.h"
#include "ecmcEthercat.h"
#include "ecmcMisc.h"
#include "ecmcGeneral.h"
#include "ecmcIoConfig.h"
#include "ecmcCom.h"
#include "ecmcPLC.h"
#include "ecmcPlugin.h"
#include "ecmcCppLogicCmd.h"
#include <iocsh.h>
#include <iocInit.h>

extern int blockCmdParserInRt;

typedef struct
{
  int      command_no;
  unsigned nCmdData;
  int      bEnabled;
  int      bExecute;
  double   position;
  double   velocity;
  double   acceleration;
  double   manualVelocitySlow;
  double   defaultAcceleration;
  double   manualVelocityFast;
} cmd_Motor_cmd_type;

static cmd_Motor_cmd_type cmd_Motor_cmd[ECMC_MAX_AXES];
static int ecmcInitDone = 0;

extern double mcuFrequency;
extern enum app_mode_type appModeStat;

// Buffers
static char cExprBuffer[ECMC_CMD_MAX_SINGLE_CMD_LENGTH];
static char cIdBuffer[ECMC_CMD_MAX_SINGLE_CMD_LENGTH];
static char cIdBuffer2[ECMC_CMD_MAX_SINGLE_CMD_LENGTH];
static char cIdBuffer3[ECMC_CMD_MAX_SINGLE_CMD_LENGTH];
static char cPlcExprBuffer[ECMC_CMD_MAX_SINGLE_CMD_LENGTH];
static char cOneCommand[ECMC_CMD_MAX_SINGLE_CMD_LENGTH];

static char *trimWhitespace(char *text) {
  char *end = NULL;

  while (*text && isspace((unsigned char)*text)) {
    text++;
  }

  end = text + strlen(text);
  while ((end > text) && isspace((unsigned char)*(end - 1))) {
    end--;
  }
  *end = '\0';

  return text;
}

static int parseUint32Value(char *text, uint32_t *value) {
  char          *end = NULL;
  unsigned long parsedValue;

  text = trimWhitespace(text);

  if (!text[0] || (text[0] == '-')) {
    return ERROR_MAIN_PARSER_INVALID_FORMAT;
  }

  errno       = 0;
  parsedValue = strtoul(text, &end, 0);
  end         = trimWhitespace(end);

  if ((errno != 0) || (end == text) || (*end != '\0') ||
      (parsedValue > UINT32_MAX)) {
    return ERROR_MAIN_PARSER_INVALID_FORMAT;
  }

  *value = (uint32_t)parsedValue;
  return 0;
}

static int parseEcVerifyProductList(
  const char *productList,
  uint32_t fallbackRevision,
  int fallbackRevisionEnabled,
  ecmcEcSlaveVerifyProduct *products,
  int *productCount) {
  char productBuffer[ECMC_CMD_MAX_SINGLE_CMD_LENGTH];
  char *token = NULL;
  int count = 0;

  if (!productList || !products || !productCount) {
    return ERROR_MAIN_PARSER_INVALID_FORMAT;
  }

  if (!productList[0] || (productList[0] == '|') ||
      (productList[strlen(productList) - 1] == '|') ||
      strstr(productList, "||")) {
    return ERROR_MAIN_PARSER_INVALID_FORMAT;
  }

  strncpy(productBuffer, productList, sizeof(productBuffer) - 1);
  productBuffer[sizeof(productBuffer) - 1] = '\0';

  token = strtok(productBuffer, "|");
  while (token) {
    char *revisionSep = strchr(token, ':');
    char *productText = token;
    char *revisionText = NULL;
    int errorCode = 0;

    if (count >= ECMC_EC_MAX_VERIFY_PRODUCTS) {
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    }

    if (revisionSep) {
      *revisionSep = '\0';
      revisionText = revisionSep + 1;

      if (strchr(revisionText, ':')) {
        return ERROR_MAIN_PARSER_INVALID_FORMAT;
      }
    }

    errorCode = parseUint32Value(productText, &products[count].productCode);
    if (errorCode) {
      return errorCode;
    }

    if (revisionText) {
      errorCode = parseUint32Value(revisionText, &products[count].revisionNum);
      if (errorCode) {
        return errorCode;
      }
      products[count].revisionCheckEnabled = products[count].revisionNum > 0;
    } else {
      products[count].revisionNum = fallbackRevision;
      products[count].revisionCheckEnabled =
        fallbackRevisionEnabled && (fallbackRevision > 0);
    }

    count++;
    token = strtok(NULL, "|");
  }

  if (count <= 0) {
    return ERROR_MAIN_PARSER_INVALID_FORMAT;
  }

  *productCount = count;
  return 0;
}

// TODO: Cleanup macros.. should not need different for different types
#define SEND_OK_OR_ERROR_AND_RETURN(function)\
        do {\
          int iRet = function;\
          if (iRet) {\
            cmd_buf_printf(buffer, "Error: %d", iRet);\
            return 0;\
          }\
          cmd_buf_printf(buffer, "OK");\
          return 0;\
        }\
        while (0)

#define SEND_RESULT_OR_ERROR_AND_RETURN_INT(function)\
        do {\
          int iRet = function;\
          if (iRet) {\
            cmd_buf_printf(buffer, "Error: %d", iRet);\
            return 0;\
          }\
          cmd_buf_printf(buffer, "%d", iValue);\
          return 0;\
        }\
        while (0)

#define SEND_RESULT_OR_ERROR_AND_RETURN_UINT(function)\
        do {\
          int iRet = function;\
          if (iRet) {\
            cmd_buf_printf(buffer, "Error: %d", iRet);\
            return 0;\
          }\
          cmd_buf_printf(buffer, "%u", u32Value);\
          return 0;\
        }\
        while (0)

#define SEND_RESULT_OR_ERROR_AND_RETURN_UINT64(function)\
        do {\
          int iRet = function;\
          if (iRet) {\
            cmd_buf_printf(buffer, "Error: %d", iRet);\
            return 0;\
          }\
          cmd_buf_printf(buffer, "%" PRIu64, u64Value);\
          return 0;\
        }\
        while (0)

#define SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(function)\
        do {\
          int iRet = function;\
          if (iRet) {\
            cmd_buf_printf(buffer, "Error: %d", iRet);\
            return 0;\
          }\
          cmd_buf_printf(buffer, "%lf", fValue);\
          return 0;\
        }\
        while (0)

#define SEND_RESULT_OR_ERROR_AND_RETURN_INT64(function)\
        do {\
          int iRet = function;\
          if (iRet) {\
            cmd_buf_printf(buffer, "Error: %d", iRet);\
            return 0;\
          }\
          cmd_buf_printf(buffer, "%" PRIu64 "", i64Value);\
          return 0;\
        }\
        while (0)

#define IF_ERROR_SEND_ERROR_AND_RETURN(function)\
        do {\
          int iRet = function;\
          if (iRet) {\
            cmd_buf_printf(buffer, "Error: %d", iRet);\
            return 0;\
          }\
        }\
        while (0)

#define RETURN_ERROR_IF_RUNTIME_CFG_CMD(cmd_name)\
        do {\
          if (appModeStat == ECMC_MODE_RUNTIME) {\
            LOGERR("%s/%s:%d: ERROR: Cfg.%s not allowed in runtime (0x%x).\n",\
                   __FILE__,\
                   __FUNCTION__,\
                   __LINE__,\
                   cmd_name,\
                   ERROR_MAIN_APP_MODE_ALREADY_RUNTIME);\
            return ERROR_MAIN_APP_MODE_ALREADY_RUNTIME;\
          }\
        }\
        while (0)

#define ECMC_COMMAND_FORMAT_ERROR 0x210000

void       init_axis(int axis_no) {
}

static int appendAsciiDataToStorageBuffer(int         storageIndex,
                                          const char *asciiData) {
  const char *current = asciiData ? strchr(asciiData, '=') : NULL;
  if (!current) {
    return ECMC_COMMAND_FORMAT_ERROR;
  }
  ++current;

  while (1) {
    char *end = NULL;
    double data = strtod(current, &end);
    if (end == current) {
      return ECMC_COMMAND_FORMAT_ERROR;
    }
    while (isspace((unsigned char)*end)) {
      ++end;
    }
    if (*end != '\0' && *end != ',') {
      return ECMC_COMMAND_FORMAT_ERROR;
    }

    int error = appendStorageBuffer(storageIndex, &data, 1);
    if (error) {
      return error;
    }
    if (*end == '\0') {
      return 0;
    }
    // A comma must be followed by another value, checked on the next pass.
    current = end + 1;
  }
}

static const char *const sFeaturesQ_str     = ".THIS.sFeatures?";
static const char *const ADSPORT_equals_str = "ADSPORT=";
static const char *const Main_dot_str       = "Main.";
static const char *const Cfg_dot_str        =  "Cfg.";


static int motorHandleADS_ADR_getInt(ecmcOutputBufferType *buffer,
                                     unsigned              adsport,
                                     unsigned              group_no,
                                     unsigned              offset_in_group,
                                     int                  *iValue) {
  if ((group_no >= 0x4000) && (group_no < 0x5000)) {
    int motor_axis_no = (int)group_no - 0x4000;

    switch (offset_in_group)
      case 0x15:
        return getAxisMonEnableAtTargetMon(motor_axis_no, iValue);
  } else if ((group_no >= 0x5000) && (group_no < 0x6000)) {
    double tmpValue;
    int    motor_axis_no = (int)group_no - 0x5000;
    int    ret;

    switch (offset_in_group) {
    case 0x6:

      /* Motor direction */
      ret     = getAxisEncScaleDenom(motor_axis_no, &tmpValue);
      *iValue = tmpValue < 0 ? 1 : 0;
      return ret;

    case 0x8:

      /* Encoder direction */
      ret     = getAxisEncScaleNum(motor_axis_no, &tmpValue);
      *iValue = tmpValue < 0 ? 1 : 0;
      return ret;

    case 0xB:

      // ADSPORT=501/.ADR.16#5001,16#B,2,2?; #low Softlimit enabled
      getAxisEnableSoftLimitBwd(motor_axis_no, iValue);
      return 0;

    case 0xC:

      // ADSPORT=501/.ADR.16#5001,16#C,2,2?; #high Softlimit enabled
      getAxisEnableSoftLimitFwd(motor_axis_no, iValue);
      return 0;

    default:
      return ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;
    }
  } else if ((group_no >= 0x6000) && (group_no < 0x7000)) {
    // group 6000
    int ret;
    int motor_axis_no = (int)group_no - 0x6000;

    switch (offset_in_group) {
    case 0x10:
      ret = getAxisMonEnableLagMon(motor_axis_no, iValue);
      return ret;

    default:
      return ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;
    }
  } else if ((group_no >= 0x7000) && (group_no < 0x8000)) {
    double fValue;
    int    ret;
    int    motor_axis_no = (int)group_no - 0x7000;

    switch (offset_in_group) {
    case 0x6:

      /* Motor direction */
      ret     = getAxisDrvScaleNum(motor_axis_no, &fValue);
      *iValue = fValue < 0 ? 1 : 0;
      return ret;

    default:
      return ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;
    }
  }

  return ERROR_MAIN_PARSER_UNKOWN_CMD;
}

static int motorHandleADS_ADR_putInt(ecmcOutputBufferType *buffer,
                                     unsigned              adsport,
                                     unsigned              group_no,
                                     unsigned              offset_in_group,
                                     int                   iValue) {
  if ((group_no >= 0x5000) && (group_no < 0x6000)) {
    int motor_axis_no = (int)group_no - 0x5000;

    // ADSPORT=501/.ADR.16#5001,16#B,2,2=1; #enable low Softlimit
    if (offset_in_group == 0xB) {
      return setAxisEnableSoftLimitBwd(motor_axis_no, iValue);
    }

    // ADSPORT=501/.ADR.16#5001,16#C,2,2=1; #enable high Softlimit
    if (offset_in_group == 0xC) {
      return setAxisEnableSoftLimitFwd(motor_axis_no, iValue);
    }
  }

  if ((group_no >= 0x4000) && (group_no < 0x5000)) {
    // int motor_axis_no = (int)indexGroup - 0x4000;
    if (offset_in_group == 0x15) {
      return 0;  /* Monitor */ /* TODO */
    }
  }

  return ERROR_MAIN_PARSER_UNKOWN_CMD;
}

static int motorHandleADS_ADR_getFloat(ecmcOutputBufferType *buffer,
                                       unsigned              adsport,
                                       unsigned              group_no,
                                       unsigned              offset_in_group,
                                       double               *fValue) {
  if (adsport == 501) {
    // group 4000
    if ((group_no >= 0x4000) && (group_no < 0x5000)) {
      int motor_axis_no = (int)group_no - 0x4000;
      int iValue;
      int ret;

      switch (offset_in_group) {
      case 0x6:

        // ADSPORT=501/.ADR.16#4001,16#6,8,5?; #Homing velocity towards cam
        return getAxisHomeVelTowardsCam(motor_axis_no, fValue);

      case 0x7:

        // ADSPORT=501/.ADR.16#4001,16#7,8,5?; #Homing velocity off cam
        return getAxisHomeVelOffCam(motor_axis_no, fValue);

      case 0x8:
        *fValue = cmd_Motor_cmd[motor_axis_no].manualVelocitySlow;
        return 0;   // ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;

      case 0x9:
        *fValue = cmd_Motor_cmd[motor_axis_no].manualVelocityFast;
        return 0;   // ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;

      case 0x16:
        return getAxisMonAtTargetTol(motor_axis_no, fValue);

      case 0x17:
        ret     = getAxisMonAtTargetTime(motor_axis_no, &iValue);
        *fValue = iValue * 1 / mcuFrequency;
        return ret;

      case 0x27:
        ret = getAxisMonEnableMaxVel(motor_axis_no, &iValue);

        if (!ret && iValue) {   /* No error and enabled */
          return getAxisMonMaxVel(motor_axis_no, fValue);
        } else {
          *fValue = 0.0;
          return 0;
        }

      case 0x101:

        // *fValue = cmd_Motor_cmd[motor_axis_no].defaultAcceleration;
        return getAxisAcceleration(motor_axis_no, fValue);

      default:
        return ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;
      }
    }

    // group 5000
    if ((group_no >= 0x5000) && (group_no < 0x6000)) {
      double tmpValue;
      int    ret;
      int    motor_axis_no = (int)group_no - 0x5000;

      switch (offset_in_group) {
      case 0xD:
        return getAxisSoftLimitPosBwd(motor_axis_no, fValue);

      case 0xE:
        return getAxisSoftLimitPosFwd(motor_axis_no, fValue);

      case 0x23:
        ret     = getAxisEncScaleNum(motor_axis_no, &tmpValue);
        *fValue = fabs(tmpValue);
        return ret;

      case 0x24:
        ret     = getAxisEncScaleDenom(motor_axis_no, &tmpValue);
        *fValue = fabs(tmpValue);
        return ret;

      default:
        return ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;
      }
    } else if ((group_no >= 0x6000) && (group_no < 0x7000)) {
      // group 6000
      double tmpValue;
      int    iValue;
      int    ret;
      int    motor_axis_no = (int)group_no - 0x6000;

      switch (offset_in_group) {
      case 0x12:
        ret     = getAxisMonPosLagTol(motor_axis_no, &tmpValue);
        *fValue = tmpValue;
        return ret;

      case 0x13:
        ret     = getAxisMonPosLagTime(motor_axis_no, &iValue);
        *fValue = iValue * 1 / mcuFrequency;
        return ret;

      default:
        return ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;
      }
    } else if ((group_no >= 0x7000) && (group_no < 0x8000)) {
      // group 7000
      double tmpValue;
      int    ret;
      int    motor_axis_no = (int)group_no - 0x7000;

      switch (offset_in_group) {
      case 0x101:
        ret     = getAxisDrvScaleNum(motor_axis_no, &tmpValue);
        *fValue = fabs(tmpValue);
        return ret;

      default:
        return ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;
      }
    }
  }

  return ERROR_MAIN_PARSER_UNKOWN_CMD;
}

/*
  ADSPORT=501/.ADR.16#5001,16#D,8,5=-13.5; #low Softlimit
  ADSPORT=501/.ADR.16#5001,16#E,8,5=140.0; #high Softlimit
*/
static int motorHandleADS_ADR_putFloat(ecmcOutputBufferType *buffer,
                                       unsigned              adsport,
                                       unsigned              group_no,
                                       unsigned              offset_in_group,
                                       double                fValue) {
  if (adsport == 501) {
    // group 4000
    if ((group_no >= 0x4000) && (group_no < 0x5000)) {
      int motor_axis_no = (int)group_no - 0x4000;
      int ret;

      // ADSPORT=501/.ADR.16#4001,16#6,8,5=200; #Homing velocity towards cam
      switch (offset_in_group) {
      case 0x6:
        return setAxisHomeVelTowardsCam(motor_axis_no, fValue);

      // ADSPORT=501/.ADR.16#4001,16#7,8,5=100; #Homing velocity off cam
      case 0x7:
        return setAxisHomeVelOffCam(motor_axis_no, fValue);

      case 0x8:
        cmd_Motor_cmd[motor_axis_no].manualVelocitySlow = fValue;
        return 0;   // ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;

      case 0x9:
        cmd_Motor_cmd[motor_axis_no].manualVelocityFast = fValue;
        return 0;   // ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;

      case 0x27:
        ret = setAxisMonEnableMaxVel(motor_axis_no, fValue != 0.0);

        if (ret) {   /* error */
          return ret;
        }
        return setAxisMonMaxVel(motor_axis_no, fValue);

      default:
        return ERROR_MAIN_PARSER_INVALID_ADS_OFFSET;
      }
    }

    // group 5000
    if ((group_no >= 0x5000) && (group_no < 0x6000)) {
      int motor_axis_no = (int)group_no - 0x5000;

      // ADSPORT=501/.ADR.16#5001,16#D,8,5=-13.5; #low Softlimit
      if (offset_in_group == 0xD) {
        return setAxisSoftLimitPosBwd(motor_axis_no, fValue);
      }

      // ADSPORT=501/.ADR.16#5001,16#E,8,5=140.0; #high Softlimit
      if (offset_in_group == 0xE) {
        return setAxisSoftLimitPosFwd(motor_axis_no, fValue);
      }

      // ADSPORT=501/.ADR.16#5001,16#23,8,5=-13.5; #Encoder scale num for axis
      if (offset_in_group == 0x23) {
        return setAxisEncScaleNum(motor_axis_no, fValue);
      }

      // ADSPORT=501/.ADR.16#5001,16#24,8,5=140.0; #Encoder scale denom for axis
      if (offset_in_group == 0x24) {
        return setAxisEncScaleDenom(motor_axis_no, fValue);
      }
    }
  }

  return ERROR_MAIN_PARSER_UNKOWN_CMD;
}

/*
  ADSPORT=501/.ADR.16#5001,16#B,2,2=1;
*/
static int motorHandleADS_ADR(const char *arg, ecmcOutputBufferType *buffer) {
  const char *myarg_1         = NULL;
  unsigned    adsport         = 0;
  unsigned    group_no        = 0;
  unsigned    offset_in_group = 0;
  unsigned    len_in_PLC      = 0;
  unsigned    type_in_PLC     = 0;
  int nvals;

  nvals = sscanf(arg, "%u/.ADR.16#%x,16#%x,%u,%u=",
                 &adsport,
                 &group_no,
                 &offset_in_group,
                 &len_in_PLC,
                 &type_in_PLC);
  LOGINFO6("%s/%s:%d "
           "nvals=%d adsport=%u group_no=0x%x offset_in_group=0x%x len_in_PLC=%u type_in_PLC=%u\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           nvals,
           adsport,
           group_no,
           offset_in_group,
           len_in_PLC,
           type_in_PLC);

  if (nvals != 5) return ERROR_MAIN_PARSER_INVALID_ADS_FORMAT;

  if (adsport != 501) return ERROR_MAIN_PARSER_INVALID_ADS_PORT;

  myarg_1 = strchr(arg, '=');

  if (myarg_1) {
    myarg_1++;  /* Jump over '=' */

    switch (type_in_PLC) {
    case 5: {
      double fValue;

      if (len_in_PLC != 8) return ERROR_MAIN_PARSER_INVALID_ADS_LEN;

      nvals = sscanf(myarg_1, "%lf", &fValue);

      if (nvals != 1) return ERROR_MAIN_PARSER_INVALID_ADS_FORMAT;

      return motorHandleADS_ADR_putFloat(buffer,
                                         adsport,
                                         group_no,
                                         offset_in_group,
                                         fValue);

      break;
    }

    case 2: {
      int iValue;

      if (len_in_PLC != 2) return ERROR_MAIN_PARSER_INVALID_ADS_LEN;

      nvals = sscanf(myarg_1, "%d", &iValue);

      if (nvals != 1) return ERROR_MAIN_PARSER_INVALID_ADS_FORMAT;

      return motorHandleADS_ADR_putInt(buffer,
                                       adsport,
                                       group_no,
                                       offset_in_group,
                                       iValue);

      break;
    }

    default:
      return ERROR_MAIN_PARSER_INVALID_ADS_FORMAT;
    }
  }
  myarg_1 = strchr(arg, '?');

  if (myarg_1) {
    int res;
    myarg_1++;  /* Jump over '?' */

    switch (type_in_PLC) {
    case 5: {
      double fValue;

      if (len_in_PLC != 8) return ERROR_MAIN_PARSER_INVALID_ADS_LEN;

      res = motorHandleADS_ADR_getFloat(buffer,
                                        adsport,
                                        group_no,
                                        offset_in_group,
                                        &fValue);

      if (res) return res;

      int errorCode = cmd_buf_printf(buffer, "%g", fValue);

      if (errorCode) {
        return errorCode;
      }
      return -1;

      break;
    }

    case 2: {
      int res;
      int iValue = -1;

      if (len_in_PLC != 2) return ERROR_MAIN_PARSER_INVALID_ADS_LEN;

      res = motorHandleADS_ADR_getInt(buffer,
                                      adsport,
                                      group_no,
                                      offset_in_group,
                                      &iValue);

      if (res) return res;

      int errorCode = cmd_buf_printf(buffer, "%d", iValue);

      if (errorCode) {
        return errorCode;
      }

      return -1;

      break;
    }

    default:
      return ERROR_MAIN_PARSER_INVALID_ADS_TYPE;
    }
  }
  return ERROR_MAIN_PARSER_UNKNOWN_ADS_CMD;
}

/**
 * \brief Handles all the configuration commands"
*/
/* Local IOC-shell opt-in. It cannot be changed through MCU-Cmd, after
 * iocInit/iocBuild, or once ECMC is running. No PV exposes this variable. */
static int allowNetworkHostCommands = 0;

int ecmcSetAllowNetworkHostCommands(int allow) {
  if (allow != 0 && allow != 1) return ERROR_MAIN_PARSER_INVALID_FORMAT;
  if (getIocState() != iocVoid || appModeStat == ECMC_MODE_RUNTIME) {
    return ERROR_MAIN_PARSER_CMD_LOCAL_ONLY;
  }
  allowNetworkHostCommands = allow;
  return 0;
}

/* These capabilities operate on host files or executable code. They belong
 * to trusted IOC configuration. The asyn command transport requires a local
 * startup opt-in and configuration mode. Match the same literal
 * command prefixes as the parsers below (after ADSPORT/Cfg normalization). */
static int cfgCommandRequiresLocalAccess(const char *command) {
  static const char *const prefixes[] = {
    "IocshCmd=", "LoadPlugin(", "LoadSafetyPlugin(", "LoadCppLogic(",
    "AppendCppLogicMacros(", "LoadPLCFile(", "LoadAxisPLCFile(",
    "LoadPLCLibFile(", "LoadLUTFile(", "LoadAxisEncLookupTable(",
    "LoadAxisDrvLookupTable(",
    "SetPLCExpr(", "AppendPLCExpr(", "AppendAxisPLCExpr(",
    "ClearPLCExpr(", "CompilePLC(", "CompileAxisPLC(", "SimLoadRecords("
  };
  size_t i;
  for (i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); ++i) {
    if (!strncmp(command, prefixes[i], strlen(prefixes[i]))) return 1;
  }
  return 0;
}

static int handleCfgCommand(const char *myarg_1, int fromNetwork) {
  int iValue        = 0;
  int iValue2       = 0;
  int iValue3       = 0;
  int iValue4       = 0;
  int iValue5       = 0;
  int iValue6       = 0;
  int iValue7       = 0;
  int iValue8       = 0;
  int iValue9       = 0;
  int iValue10      = 0;
  int nvals         = 0;
  uint64_t u64Value = 0;
  uint64_t u64Value2 = 0;
  uint64_t u64Value3 = 0;
  uint64_t u64Value4 = 0;
  double   dValue   = 0;
  double   dValue2  = 0;
  double   dValue3  = 0;
  double   dValue4  = 0;
  double   dValue5  = 0;
  double   dValue6  = 0;
  int      cfgFastSetAxisCntrl = 0;
  int      cfgFastSetAxisMon   = 0;
  int      cfgFastSetAxisDrv   = 0;
  int      cfgFastSetAxisEnc   = 0;

  if (fromNetwork && cfgCommandRequiresLocalAccess(myarg_1)) {
    if (!allowNetworkHostCommands) return ERROR_MAIN_PARSER_CMD_LOCAL_ONLY;
    // Opt-in permits commissioning, never runtime code/file replacement.
    if (appModeStat == ECMC_MODE_RUNTIME) return ERROR_MAIN_APP_MODE_ALREADY_RUNTIME;
  }

  cfgFastSetAxisCntrl = !strncmp(myarg_1, "SetAxisCntrl", 12);
  cfgFastSetAxisMon   = !strncmp(myarg_1, "SetAxisMon", 10);
  cfgFastSetAxisDrv   = !strncmp(myarg_1, "SetAxisDrv", 10) ||
                        !strncmp(myarg_1, "LoadAxisDrvLookupTable", 22);
  cfgFastSetAxisEnc   = !strncmp(myarg_1, "SetAxisEnc", 10) ||
                        !strncmp(myarg_1, "AddAxisEnc", 10) ||
                        !strncmp(myarg_1, "SelectAxisEnc", 13) ||
                        !strncmp(myarg_1, "LoadAxisEncLookupTable", 22) ||
                        !strncmp(myarg_1, "CreateMasterSlaveSM", 19) ||
                        !strncmp(myarg_1, "SetMstSlvAtTgtTimeout", 21);

  /// "Cfg.SetBlockCfgCmdsInRuntime(block)"
  nvals = sscanf(myarg_1, "SetBlockCfgCmdsInRuntime(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetBlockCfgCmdsInRuntime");
    blockCmdParserInRt = iValue ? 1 : 0;
    return 0;
  }

  if ((appModeStat == ECMC_MODE_RUNTIME) &&
      blockCmdParserInRt) {
    LOGERR("%s/%s:%d: ERROR: Cfg.%s blocked in runtime (0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           myarg_1,
           ERROR_MAIN_PARSER_CMD_BLOCKED_IN_RUNTIME);
    return ERROR_MAIN_PARSER_CMD_BLOCKED_IN_RUNTIME;
  }

  // Fast path: jump directly to axis-set command region for heavy groups.
  if (cfgFastSetAxisCntrl || cfgFastSetAxisMon || cfgFastSetAxisDrv || cfgFastSetAxisEnc) {
    goto parse_cfg_axis_commands;
  }

  /// "Cfg.SetAppMode(mode)"
  nvals = sscanf(myarg_1, "SetAppMode(%d)", &iValue);

  if (nvals == 1) {
    if ((appModeStat == ECMC_MODE_RUNTIME) && (iValue == ECMC_MODE_RUNTIME)) {
      LOGWARNING("%s/%s:%d: WARNING: Cfg.SetAppMode(%d) ignored in runtime; already in requested mode.\n",
              __FILE__,
              __FUNCTION__,
              __LINE__,
              iValue);
      return 0;
    }
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetAppMode");
    return setAppMode(iValue);
  }

  /// "Cfg.ValidateConfig()"
  nvals = strcmp(myarg_1, "ValidateConfig()");

  if (nvals == 0) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("ValidateConfig");
    return validateConfig();
  }

  // Backend selection precedes device creation; signal paths do not change.
  if (strncmp(myarg_1, "SetIoBackend(", 13) == 0) {
    int end = 0;
    nvals = sscanf(myarg_1, "SetIoBackend(%d,%d)%n", &iValue, &iValue2, &end);
    if (nvals != 2 || !end || myarg_1[end]) return ERROR_MAIN_PARSER_INVALID_FORMAT;
    return setIoBackend(iValue, iValue2);
  }
  if (strncmp(myarg_1, "SimSetValue(", 12) == 0) {
    int end = 0;
    nvals = sscanf(myarg_1, "SimSetValue(%1023[^,],%1023[^)])%n", cIdBuffer, cIdBuffer2, &end);
    if (nvals != 2 || !end || myarg_1[end]) return ERROR_MAIN_PARSER_INVALID_FORMAT;
    return setSimulationValue(trimWhitespace(cIdBuffer), trimWhitespace(cIdBuffer2));
  }
  if (strncmp(myarg_1, "SimLoadRecords(", 15) == 0) {
    int end = 0;
    nvals = sscanf(myarg_1, "SimLoadRecords(%1023[^)])%n", cIdBuffer, &end);
    if (nvals != 1 || !end || myarg_1[end]) return ERROR_MAIN_PARSER_INVALID_FORMAT;
    return loadSimulationRecords(trimWhitespace(cIdBuffer));
  }
  if (strncmp(myarg_1, "SimSetHealthy(", 14) == 0) {
    int end = 0;
    nvals = sscanf(myarg_1, "SimSetHealthy(%d,%d)%n", &iValue, &iValue2, &end);
    if (nvals != 2 || !end || myarg_1[end]) return ERROR_MAIN_PARSER_INVALID_FORMAT;
    return setSimulationHealthy(iValue, iValue2);
  }

  // Bind a scalar source to a normal axis input; all strings are bounded.
  if (strncmp(myarg_1, "LinkDataToObject(", 17) == 0) {
    int parsedEnd = 0;
    nvals = sscanf(myarg_1, "LinkDataToObject(%1023[^,],%1023[^,],%d)%n",
                   cIdBuffer, cIdBuffer2, &iValue, &parsedEnd);
    if (nvals != 3 || !parsedEnd || myarg_1[parsedEnd] != '\0')
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    return linkDataToObject(trimWhitespace(cIdBuffer), trimWhitespace(cIdBuffer2), iValue);
  }
  if (strncmp(myarg_1, "UnlinkDataFromObject(", 21) == 0) {
    int parsedEnd = 0;
    nvals = sscanf(myarg_1, "UnlinkDataFromObject(%1023[^)])%n", cIdBuffer, &parsedEnd);
    if (nvals != 1 || !parsedEnd || myarg_1[parsedEnd] != '\0')
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    return unlinkDataFromObject(trimWhitespace(cIdBuffer));
  }

  /// "Cfg.SetStartupGate(enable)"
  nvals = sscanf(myarg_1, "SetStartupGate(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetStartupGate");
    return setStartupGate(iValue);
  }

  /// "Cfg.SetEcStartupTimeout(timeSeconds)"
  nvals = sscanf(myarg_1, "SetEcStartupTimeout(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetEcStartupTimeout");
    return setEcStartupTimeout(iValue);
  }

  /// "Cfg.SetSampleRate(double sampleRate)"
  nvals = sscanf(myarg_1, "SetSampleRate(%lf)", &dValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetSampleRate");
    return setSampleRate(dValue);
  }

  /// "Cfg.SetSamplePeriodMs(double samplePeriodMs)"
  nvals = sscanf(myarg_1, "SetSamplePeriodMs(%lf)", &dValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetSamplePeriodMs");
    return setSamplePeriodMs(dValue);
  }

  /// "Cfg.SetPVTControllerTrgDurMs(double durationMs)"
  nvals = sscanf(myarg_1, "SetPVTControllerTrgDurMs(%lf)", &dValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetPVTControllerTrgDurMs");
    return setPVTControllerTrgDurMs(dValue);
  }

  /// "Cfg.CreateAxis(axisIndex, axisType, drvType,trajType)"
  nvals = sscanf(myarg_1,
                 "CreateAxis(%d,%d,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateAxis");
    return createAxis(iValue, iValue2, iValue3, iValue4);
  }


  /// "Cfg.CreateAxis(axisIndex, axisType, drvType)"
  nvals = sscanf(myarg_1, "CreateAxis(%d,%d,%d)", &iValue, &iValue2, &iValue3);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateAxis");
    return createAxis(iValue, iValue2, iValue3, 0);
  }

  /// "Cfg.CreateAxis(axisIndex, axisType)"
  // Defaults as stepper drive
  nvals = sscanf(myarg_1, "CreateAxis(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateAxis");
    return createAxis(iValue, iValue2, 0, 0);
  }

  /// "Cfg.CreateAxis(axisIndex)"
  // Defaults as real axis with stepper drive
  nvals = sscanf(myarg_1, "CreateAxis(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateAxis");
    return createAxis(iValue, 1, 0, 0);
  }

  /// "Cfg.CreateDefaultAxis(axisIndex)"
  // Defaults as real axis with stepper drive and trapezoidal traj generator
  nvals = sscanf(myarg_1, "CreateDefaultAxis(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateDefaultAxis");
    return createAxis(iValue, 1, 0, 0);
  }

  /// "Cfg.CreateMotionSeq(seqIndex,maxSteps,portName)"
  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1, "CreateMotionSeq(%d,%d,%[^)])", &iValue, &iValue2, cIdBuffer);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateMotionSeq");
    return createMotionSeq(iValue, iValue2, cIdBuffer);
  }

  /// "Cfg.CreateMotionSeq(seqIndex,maxSteps)"
  nvals = sscanf(myarg_1, "CreateMotionSeq(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateMotionSeq");
    return createMotionSeq(iValue, iValue2, NULL);
  }

  /// "Cfg.CreateMotionSeq(seqIndex)"
  nvals = sscanf(myarg_1, "CreateMotionSeq(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateMotionSeq");
    return createMotionSeq(iValue, 32, NULL);
  }

  /// "Cfg.SeqNop(seqIndex,stepIndex)"
  nvals = sscanf(myarg_1, "SeqNop(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqNop");
    return setMotionSeqNop(iValue, iValue2);
  }

  /// "Cfg.SeqWaitTime(seqIndex,stepIndex,waitMs)"
  nvals = sscanf(myarg_1, "SeqWaitTime(%d,%d,%lf)", &iValue, &iValue2, &dValue);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqWaitTime");
    return setMotionSeqWaitTime(iValue, iValue2, dValue);
  }

  /// "Cfg.SeqRunSeq(seqIndex,stepIndex,childSeqIndex,timeoutMs)"
  nvals = sscanf(myarg_1, "SeqRunSeq(%d,%d,%d,%lf)", &iValue, &iValue2, &iValue3, &dValue);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqRunSeq");
    return setMotionSeqRunSeq(iValue, iValue2, iValue3, dValue);
  }

  /// "Cfg.SeqArmPosTrigger(seqIndex,stepIndex,triggerId,axis,item,startPos,interval,endPos,value,pulseMs)"
  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SeqArmPosTrigger(%d,%d,%d,%d,%[^,],%lf,%lf,%lf,%lf,%lf)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 cIdBuffer,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &dValue5);

  if (nvals == 10) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqArmPosTrigger");
    return setMotionSeqArmPosTrigger(iValue,
                                     iValue2,
                                     iValue3,
                                     iValue4,
                                     cIdBuffer,
                                     dValue,
                                     dValue2,
                                     dValue3,
                                     dValue4,
                                     dValue5);
  }

  /// "Cfg.SeqArmTimeTrigger(seqIndex,stepIndex,triggerId,item,delayMs,periodMs,count,value,pulseMs)"
  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SeqArmTimeTrigger(%d,%d,%d,%[^,],%lf,%lf,%d,%lf,%lf)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 cIdBuffer,
                 &dValue,
                 &dValue2,
                 &iValue4,
                 &dValue3,
                 &dValue4);

  if (nvals == 9) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqArmTimeTrigger");
    return setMotionSeqArmTimeTrigger(iValue,
                                      iValue2,
                                      iValue3,
                                      cIdBuffer,
                                      dValue,
                                      dValue2,
                                      iValue4,
                                      dValue3,
                                      dValue4);
  }

  /// "Cfg.SeqWaitTriggerDone(seqIndex,stepIndex,triggerId,timeoutMs)"
  nvals = sscanf(myarg_1, "SeqWaitTriggerDone(%d,%d,%d,%lf)", &iValue, &iValue2, &iValue3, &dValue);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqWaitTriggerDone");
    return setMotionSeqWaitTriggerDone(iValue, iValue2, iValue3, dValue);
  }

  /// "Cfg.SeqReset(seqIndex,stepIndex,axis,timeoutMs,wait)"
  nvals = sscanf(myarg_1, "SeqReset(%d,%d,%d,%lf,%d)", &iValue, &iValue2, &iValue3, &dValue, &iValue4);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqReset");
    return setMotionSeqResetWait(iValue, iValue2, iValue3, dValue, iValue4);
  }

  /// "Cfg.SeqReset(seqIndex,stepIndex,axis,timeoutMs)"
  nvals = sscanf(myarg_1, "SeqReset(%d,%d,%d,%lf)", &iValue, &iValue2, &iValue3, &dValue);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqReset");
    return setMotionSeqReset(iValue, iValue2, iValue3, dValue);
  }

  /// "Cfg.SeqPower(seqIndex,stepIndex,axis,enable,timeoutMs,wait)"
  nvals = sscanf(myarg_1,
                 "SeqPower(%d,%d,%d,%d,%lf,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &dValue,
                 &iValue5);

  if (nvals == 6) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqPower");
    return setMotionSeqPowerWait(iValue, iValue2, iValue3, iValue4, dValue, iValue5);
  }

  /// "Cfg.SeqPower(seqIndex,stepIndex,axis,enable,timeoutMs)"
  nvals = sscanf(myarg_1, "SeqPower(%d,%d,%d,%d,%lf)", &iValue, &iValue2, &iValue3, &iValue4, &dValue);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqPower");
    return setMotionSeqPower(iValue, iValue2, iValue3, iValue4, dValue);
  }

  /// "Cfg.SeqHome(seqIndex,stepIndex,axis,homeSeq,homePos,velTowardsCam,velOffCam,acc,dec,timeoutMs,wait)"
  nvals = sscanf(myarg_1,
                 "SeqHome(%d,%d,%d,%d,%lf,%lf,%lf,%lf,%lf,%lf,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &dValue5,
                 &dValue6,
                 &iValue5);

  if (nvals == 11) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqHome");
    return setMotionSeqHomeWait(iValue,
                                iValue2,
                                iValue3,
                                iValue4,
                                dValue,
                                dValue2,
                                dValue3,
                                dValue4,
                                dValue5,
                                dValue6,
                                iValue5);
  }

  /// "Cfg.SeqHome(seqIndex,stepIndex,axis,homeSeq,homePos,velTowardsCam,velOffCam,acc,dec,timeoutMs)"
  nvals = sscanf(myarg_1,
                 "SeqHome(%d,%d,%d,%d,%lf,%lf,%lf,%lf,%lf,%lf)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &dValue5,
                 &dValue6);

  if (nvals == 10) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqHome");
    return setMotionSeqHome(iValue,
                            iValue2,
                            iValue3,
                            iValue4,
                            dValue,
                            dValue2,
                            dValue3,
                            dValue4,
                            dValue5,
                            dValue6);
  }

  /// "Cfg.SeqMoveAbs(seqIndex,stepIndex,axis,pos,vel,acc,dec,timeoutMs,wait)"
  nvals = sscanf(myarg_1,
                 "SeqMoveAbs(%d,%d,%d,%lf,%lf,%lf,%lf,%lf,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &dValue5,
                 &iValue4);

  if (nvals == 9) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqMoveAbs");
    return setMotionSeqMoveAbsWait(iValue,
                                   iValue2,
                                   iValue3,
                                   dValue,
                                   dValue2,
                                   dValue3,
                                   dValue4,
                                   dValue5,
                                   iValue4);
  }

  /// "Cfg.SeqMoveAbs(seqIndex,stepIndex,axis,pos,vel,acc,dec,timeoutMs)"
  nvals = sscanf(myarg_1,
                 "SeqMoveAbs(%d,%d,%d,%lf,%lf,%lf,%lf,%lf)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &dValue5);

  if (nvals == 8) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqMoveAbs");
    return setMotionSeqMoveAbs(iValue, iValue2, iValue3, dValue, dValue2, dValue3, dValue4, dValue5);
  }

  /// "Cfg.SeqMoveRel(seqIndex,stepIndex,axis,dist,vel,acc,dec,timeoutMs,wait)"
  nvals = sscanf(myarg_1,
                 "SeqMoveRel(%d,%d,%d,%lf,%lf,%lf,%lf,%lf,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &dValue5,
                 &iValue4);

  if (nvals == 9) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqMoveRel");
    return setMotionSeqMoveRelWait(iValue,
                                   iValue2,
                                   iValue3,
                                   dValue,
                                   dValue2,
                                   dValue3,
                                   dValue4,
                                   dValue5,
                                   iValue4);
  }

  /// "Cfg.SeqMoveRel(seqIndex,stepIndex,axis,dist,vel,acc,dec,timeoutMs)"
  nvals = sscanf(myarg_1,
                 "SeqMoveRel(%d,%d,%d,%lf,%lf,%lf,%lf,%lf)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &dValue5);

  if (nvals == 8) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqMoveRel");
    return setMotionSeqMoveRel(iValue, iValue2, iValue3, dValue, dValue2, dValue3, dValue4, dValue5);
  }

  /// "Cfg.SeqMoveVel(seqIndex,stepIndex,axis,vel,acc,dec,timeoutMs,wait,tolerance)"
  nvals = sscanf(myarg_1,
                 "SeqMoveVel(%d,%d,%d,%lf,%lf,%lf,%lf,%d,%lf)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &iValue4,
                 &dValue5);

  if (nvals == 9) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqMoveVel");
    return setMotionSeqMoveVelWait(iValue,
                                   iValue2,
                                   iValue3,
                                   dValue,
                                   dValue2,
                                   dValue3,
                                   dValue4,
                                   iValue4,
                                   dValue5);
  }

  /// "Cfg.SeqMoveVel(seqIndex,stepIndex,axis,vel,acc,dec,timeoutMs)"
  nvals = sscanf(myarg_1,
                 "SeqMoveVel(%d,%d,%d,%lf,%lf,%lf,%lf)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4);

  if (nvals == 7) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqMoveVel");
    return setMotionSeqMoveVel(iValue, iValue2, iValue3, dValue, dValue2, dValue3, dValue4);
  }

  /// "Cfg.SeqHalt(seqIndex,stepIndex,axis,timeoutMs,wait)"
  nvals = sscanf(myarg_1, "SeqHalt(%d,%d,%d,%lf,%d)", &iValue, &iValue2, &iValue3, &dValue, &iValue4);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqHalt");
    return setMotionSeqHaltWait(iValue, iValue2, iValue3, dValue, iValue4);
  }

  /// "Cfg.SeqHalt(seqIndex,stepIndex,axis,timeoutMs)"
  nvals = sscanf(myarg_1, "SeqHalt(%d,%d,%d,%lf)", &iValue, &iValue2, &iValue3, &dValue);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqHalt");
    return setMotionSeqHalt(iValue, iValue2, iValue3, dValue);
  }

  /// "Cfg.SeqWaitInPos(seqIndex,stepIndex,axis,timeoutMs)"
  nvals = sscanf(myarg_1, "SeqWaitInPos(%d,%d,%d,%lf)", &iValue, &iValue2, &iValue3, &dValue);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqWaitInPos");
    return setMotionSeqWaitInPos(iValue, iValue2, iValue3, dValue);
  }

  /// "Cfg.SeqSetEncHomed(seqIndex,stepIndex,axis,homed)"
  nvals = sscanf(myarg_1, "SeqSetEncHomed(%d,%d,%d,%d)", &iValue, &iValue2, &iValue3, &iValue4);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqSetEncHomed");
    return setMotionSeqSetEncHomed(iValue, iValue2, iValue3, iValue4);
  }

  /// "Cfg.SeqSetItem(seqIndex,stepIndex,item,value,timeoutMs)"
  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SeqSetItem(%d,%d,%[^,],%lf,%lf)",
                 &iValue,
                 &iValue2,
                 cIdBuffer,
                 &dValue,
                 &dValue2);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqSetItem");
    return setMotionSeqSetItem(iValue, iValue2, cIdBuffer, dValue, dValue2);
  }

  /// "Cfg.SeqWaitItem(seqIndex,stepIndex,item,op,value,timeoutMs)"
  cIdBuffer[0] = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SeqWaitItem(%d,%d,%[^,],%[^,],%lf,%lf)",
                 &iValue,
                 &iValue2,
                 cIdBuffer,
                 cIdBuffer2,
                 &dValue,
                 &dValue2);

  if (nvals == 6) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqWaitItem");
    return setMotionSeqWaitItem(iValue, iValue2, cIdBuffer, cIdBuffer2, dValue, dValue2);
  }

  /// "Cfg.SeqExitItem(seqIndex,stepIndex,item,op,value,timeoutMs)"
  cIdBuffer[0] = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SeqExitItem(%d,%d,%[^,],%[^,],%lf,%lf)",
                 &iValue,
                 &iValue2,
                 cIdBuffer,
                 cIdBuffer2,
                 &dValue,
                 &dValue2);

  if (nvals == 6) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqExitItem");
    return setMotionSeqExitItem(iValue, iValue2, cIdBuffer, cIdBuffer2, dValue, dValue2);
  }

  /// "Cfg.SeqBranchItem(seqIndex,stepIndex,item,op,value,trueStep,falseStep)"
  cIdBuffer[0] = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SeqBranchItem(%d,%d,%[^,],%[^,],%lf,%d,%d)",
                 &iValue,
                 &iValue2,
                 cIdBuffer,
                 cIdBuffer2,
                 &dValue,
                 &iValue3,
                 &iValue4);

  if (nvals == 7) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqBranchItem");
    return setMotionSeqBranchItem(iValue, iValue2, cIdBuffer, cIdBuffer2, dValue, iValue3, iValue4);
  }

  /// "Cfg.SeqBranchItem(seqIndex,stepIndex,item,op,value,trueStep)"
  cIdBuffer[0] = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SeqBranchItem(%d,%d,%[^,],%[^,],%lf,%d)",
                 &iValue,
                 &iValue2,
                 cIdBuffer,
                 cIdBuffer2,
                 &dValue,
                 &iValue3);

  if (nvals == 6) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqBranchItem");
    return setMotionSeqBranchItem(iValue, iValue2, cIdBuffer, cIdBuffer2, dValue, iValue3, -1);
  }

  /// "Cfg.SeqGotoStep(seqIndex,stepIndex,targetStep)"
  nvals = sscanf(myarg_1, "SeqGotoStep(%d,%d,%d)", &iValue, &iValue2, &iValue3);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SeqGotoStep");
    return setMotionSeqGotoStep(iValue, iValue2, iValue3);
  }

  /// "Cfg.InsertMotionSeqStep(seqIndex,stepIndex)"
  nvals = sscanf(myarg_1, "InsertMotionSeqStep(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("InsertMotionSeqStep");
    return insertMotionSeqStep(iValue, iValue2);
  }

  /// "Cfg.DeleteMotionSeqStep(seqIndex,stepIndex)"
  nvals = sscanf(myarg_1, "DeleteMotionSeqStep(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("DeleteMotionSeqStep");
    return deleteMotionSeqStep(iValue, iValue2);
  }

  /// "Cfg.SetMotionSeqStep(seqIndex,stepIndex,enabled,action,axis,position,velocity,acceleration,deceleration,timeoutMs)"
  nvals = sscanf(myarg_1,
                 "SetMotionSeqStep(%d,%d,%d,%d,%d,%lf,%lf,%lf,%lf,%lf)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5,
                 &dValue,
                 &dValue2,
                 &dValue3,
                 &dValue4,
                 &dValue5);

  if (nvals == 10) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetMotionSeqStep");
    return setMotionSeqStep(iValue,
                            iValue2,
                            iValue3,
                            iValue4,
                            iValue5,
                            dValue,
                            dValue2,
                            dValue3,
                            dValue4,
                            dValue5);
  }

  /// "Cfg.SetMotionSeqStepText(seqIndex,stepIndex,name,transition,onError,args)"
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  cIdBuffer3[0] = '\0';
  cExprBuffer[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SetMotionSeqStepText(%d,%d,%[^,],%[^,],%[^,],%[^)])",
                 &iValue,
                 &iValue2,
                 cIdBuffer,
                 cIdBuffer2,
                 cIdBuffer3,
                 cExprBuffer);

  if (nvals == 6) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetMotionSeqStepText");
    return setMotionSeqStepText(iValue,
                                iValue2,
                                cIdBuffer,
                                cIdBuffer2,
                                cIdBuffer3,
                                cExprBuffer);
  }

  /// "Cfg.SetMotionSeqStepText(seqIndex,stepIndex,name,transition,onError)"
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  cIdBuffer3[0] = '\0';
  nvals = sscanf(myarg_1,
                 "SetMotionSeqStepText(%d,%d,%[^,],%[^,],%[^)])",
                 &iValue,
                 &iValue2,
                 cIdBuffer,
                 cIdBuffer2,
                 cIdBuffer3);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetMotionSeqStepText");
    return setMotionSeqStepText(iValue,
                                iValue2,
                                cIdBuffer,
                                cIdBuffer2,
                                cIdBuffer3,
                                "");
  }

  /// "Cfg.CompileMotionSeq(seqIndex)"
  nvals = sscanf(myarg_1, "CompileMotionSeq(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CompileMotionSeq");
    return compileMotionSeq(iValue);
  }

  /// "Cfg.ArmMotionSeq(seqIndex)"
  nvals = sscanf(myarg_1, "ArmMotionSeq(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("ArmMotionSeq");
    return armMotionSeq(iValue);
  }

  /// "Cfg.StartMotionSeq(seqIndex)"
  nvals = sscanf(myarg_1, "StartMotionSeq(%d)", &iValue);

  if (nvals == 1) {
    return startMotionSeq(iValue);
  }

  /// "Cfg.StopMotionSeq(seqIndex)"
  nvals = sscanf(myarg_1, "StopMotionSeq(%d)", &iValue);

  if (nvals == 1) {
    return stopMotionSeq(iValue);
  }

  /// "Cfg.ResetMotionSeq(seqIndex)"
  nvals = sscanf(myarg_1, "ResetMotionSeq(%d)", &iValue);

  if (nvals == 1) {
    return resetMotionSeq(iValue);
  }

  /// "Cfg.ReportMotionSeq(seqIndex,stepIndex)"
  nvals = sscanf(myarg_1, "ReportMotionSeq(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("ReportMotionSeq");
    return reportMotionSeq(iValue, iValue2);
  }

  /// "Cfg.ReportMotionSeq(seqIndex)"
  nvals = sscanf(myarg_1, "ReportMotionSeq(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("ReportMotionSeq");
    return reportMotionSeq(iValue, -1);
  }

  /// "Cfg.AddAxisGroup(groupName)"
  cIdBuffer[0]  = '\0';
  nvals = sscanf(myarg_1, "AddAxisGroup(%[^)])",                
                 cIdBuffer);
  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AddAxisGroup");
    return addAxisGroup(cIdBuffer);
  }

  /// "Cfg.AddAxisToGroupByName(axisIndex,groupName,createGroup)"
  cIdBuffer[0]  = '\0';
  nvals = sscanf(myarg_1, "AddAxisToGroupByName(%d,%[^,],%d)",
                &iValue,
                 cIdBuffer,
                &iValue2);
  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AddAxisToGroupByName");
    return addAxisToGroupByNameCreate(iValue,cIdBuffer,iValue2);
  }

  /// "Cfg.AddAxisToGroupByName(axisIndex,groupName)"
  cIdBuffer[0]  = '\0';
  nvals = sscanf(myarg_1, "AddAxisToGroupByName(%d,%[^)])",
                &iValue,
                 cIdBuffer);
  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AddAxisToGroupByName");
    return addAxisToGroupByName(iValue,cIdBuffer);
  }

  /// "Cfg.AddAxisToGroupByIndex(axisIndex,groupIndex)"
  cIdBuffer[0]  = '\0';
  nvals = sscanf(myarg_1, "AddAxisToGroupByIndex(%d,%d)",
                &iValue,
                &iValue2);
  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AddAxisToGroupByIndex");
    return addAxisToGroupByIndex(iValue,iValue2);
  }

  /// "Cfg.CreatePLC(int index, double cycleTimeMs)"
  nvals = sscanf(myarg_1, "CreatePLC(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreatePLC");
    return createPLC(iValue, dValue, 0);
  }

  /// "Cfg.CreatePLC(int index)"
  nvals = sscanf(myarg_1, "CreatePLC(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreatePLC");
    return createPLC(iValue, 1, 0);
  }

  /// "Cfg.DeletePLC(int index)"
  nvals = sscanf(myarg_1, "DeletePLC(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("DeletePLC");
    return deletePLC(iValue);
  }

  if (strncmp(myarg_1, "SetOnlinePlcWrites(", sizeof("SetOnlinePlcWrites(")-1) == 0) {
    int end = 0;
    nvals = sscanf(myarg_1, "SetOnlinePlcWrites(%d)%n", &iValue, &end);
    if (nvals == 1 && end && !myarg_1[end]) return setOnlinePlcWrites(iValue);
  }

  /// "Cfg.SetPLCEnable(int index,int enable)"
  nvals = sscanf(myarg_1, "SetPLCEnable(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setPLCEnable(iValue, iValue2);
  }

  /// "Cfg.SetPLCStartAfterEpics(int index,int enable)"
  nvals = sscanf(myarg_1, "SetPLCStartAfterEpics(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setPLCStartAfterEpics(iValue, iValue2);
  }

  /// "Cfg.LinkEcEntryToObject(ecEntryPathString,objPathString)"
  // ec0.s1.POSITION.-1
  // ax1.enc.actpos
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "LinkEcEntryToObject(%[^,],%[^)])",
                         cIdBuffer,
                         cIdBuffer2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToObject");
    return linkEcEntryToObject(cIdBuffer, cIdBuffer2);
  }

  /// "Cfg.LinkEcEntryToObject(ecEntryPathString,objPathString)"
  // Allow empty entryIdString (no action will be taken)
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals         = sscanf(myarg_1, "LinkEcEntryToObject(,%[^)])", cIdBuffer2);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToObject");
    return 0;
  }

  /// "Cfg.LinkEcEntryToObject(ecEntryPathString,objPathString)"
  // Allow empty
  nvals = strcmp(myarg_1, "LinkEcEntryToObject(,)");

  if (nvals == 0) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToObject");
    return 0;
  }

  /// "Cfg.LinkEcEntryToAxisEncoder(slaveBusPosition,entryIdString,
  /// axisIndex,encoderEntryIndex,entrybitIndex)"
  cIdBuffer[0] = '\0';
  nvals        = sscanf(myarg_1,
                        "LinkEcEntryToAxisEncoder(%d,%[^,],%d,%d,%d)",
                        &iValue,
                        cIdBuffer,
                        &iValue3,
                        &iValue4,
                        &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToAxisEncoder");
    return linkEcEntryToAxisEnc(iValue, cIdBuffer, iValue3, iValue4, iValue5);
  }

  /// "Cfg.LinkEcEntryToAxisPositionCompare(slaveBusPosition,entryIdString,
  /// axisIndex,compareEntryIndex,entrybitIndex)"
  cIdBuffer[0] = '\0';
  nvals        = sscanf(myarg_1,
                        "LinkEcEntryToAxisPositionCompare(%d,%[^,],%d,%d,%d)",
                        &iValue,
                        cIdBuffer,
                        &iValue3,
                        &iValue4,
                        &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToAxisPositionCompare");
    return linkEcEntryToAxisPositionCompare(iValue, cIdBuffer, iValue3, iValue4, iValue5);
  }

  /// "Cfg.LinkEcEntryToAxisPositionCompare(ecEntryPathString,axisIndex,compareEntryIndex)"
  cIdBuffer[0] = '\0';
  nvals        = sscanf(myarg_1,
                        "LinkEcEntryToAxisPositionCompare(%[^,],%d,%d)",
                        cIdBuffer,
                        &iValue3,
                        &iValue4);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToAxisPositionCompare");
    return linkEcEntryToAxisPositionComparePath(cIdBuffer, iValue3, iValue4);
  }

  /// "Cfg.AxisPositionCompareConfigure(axisIndex,minLeadNs,maxLeadNs,activateIdle,activateSchedule,pulseWidthNs,resetValue)"
  nvals = sscanf(myarg_1,
                 "AxisPositionCompareConfigure(%d,%" SCNu64 ",%" SCNu64 ",%d,%d,%" SCNu64 ",%" SCNu64 ")",
                 &iValue,
                 &u64Value,
                 &u64Value2,
                 &iValue4,
                 &iValue5,
                 &u64Value3,
                 &u64Value4);

  if (nvals == 7) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AxisPositionCompareConfigure");
    return axisPositionCompareConfigure(iValue,
                                        u64Value,
                                        u64Value2,
                                        (uint64_t)iValue4,
                                        (uint64_t)iValue5,
                                        u64Value3,
                                        u64Value4);
  }

  /// "Cfg.AxisPositionCompareConfigure(axisIndex,minLeadNs,maxLeadNs,activateIdle,activateSchedule)"
  nvals = sscanf(myarg_1,
                 "AxisPositionCompareConfigure(%d,%" SCNu64 ",%" SCNu64 ",%d,%d)",
                 &iValue,
                 &u64Value,
                 &u64Value2,
                 &iValue4,
                 &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AxisPositionCompareConfigure");
    return axisPositionCompareConfigure(iValue,
                                        u64Value,
                                        u64Value2,
                                        (uint64_t)iValue4,
                                        (uint64_t)iValue5,
                                        0,
                                        0);
  }

  /// "Cfg.LinkEcEntryToAxisDrive(slaveBusPosition,entryIdString,
  /// axisIndex,driveEntryIndex,entrybitIndex)"
  cIdBuffer[0] = '\0';
  iValue5      = -10;
  nvals        = sscanf(myarg_1,
                        "LinkEcEntryToAxisDrive(%d,%[^,],%d,%d,%d)",
                        &iValue,
                        cIdBuffer,
                        &iValue3,
                        &iValue4,
                        &iValue5);

  // Allow empty entryIdString and/or entrybitIndex
  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToAxisDrive");
    return linkEcEntryToAxisDrv(iValue, cIdBuffer, iValue3, iValue4, iValue5);
  }

  // Allow empty entryIdString
  cIdBuffer[0] = '\0';
  nvals        = sscanf(myarg_1,
                        "LinkEcEntryToAxisDrive(%d,,%d,%d,%d)",
                        &iValue,
                        &iValue3,
                        &iValue4,
                        &iValue5);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToAxisDrive");
    return linkEcEntryToAxisDrv(iValue, cIdBuffer, iValue3, iValue4, iValue5);
  }

  /// "Cfg.LinkEcEntryToAxisMonitor(slaveBusPosition,entryIdString,
  /// axisIndex,monitorEntryIndex,entrybitIndex)"
  nvals = sscanf(myarg_1,
                 "LinkEcEntryToAxisMonitor(%d,%[^,],%d,%d,%d)",
                 &iValue,
                 cIdBuffer,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToAxisMonitor");
    return linkEcEntryToAxisMon(iValue, cIdBuffer, iValue3, iValue4, iValue5);
  }

  /// "Cfg.LinkEcEntryToEcStatusOutput(slaveBusPosition,entryIdString)"
  nvals = sscanf(myarg_1,
                 "LinkEcEntryToEcStatusOutput(%d,%[^)])",
                 &iValue,
                 cIdBuffer);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToEcStatusOutput");
    return linkEcEntryToEcStatusOutput(iValue, cIdBuffer);
  }

  /// "Cfg.LinkEcEntryToAxisStatusOutput(slaveBusPosition,entryIdString)"
  nvals = sscanf(myarg_1,
                 "LinkEcEntryToAxisStatusOutput(%d,%[^,],%d)",
                 &iValue,
                 cIdBuffer,
                 &iValue2);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LinkEcEntryToAxisStatusOutput");
    return linkEcEntryToAxisStatusOutput(iValue, cIdBuffer, iValue2);
  }

  /// "Cfg.WriteEcEntryIDString(slaveBusPosition,entryIdString,value)"
  nvals = sscanf(myarg_1,
                 "WriteEcEntryIDString(%d,%[^,],%" SCNu64 ")",
                 &iValue,
                 cIdBuffer,
                 &u64Value);

  if (nvals == 3) {
    return writeEcEntryIDString(iValue, cIdBuffer, u64Value);
  }

  /// "Cfg.WriteEcEntryEcPath(ecPath,value)"
  nvals = sscanf(myarg_1,
                 "WriteEcEntryEcPath(%[^,],%[^)])",
                 cIdBuffer,
                 cIdBuffer2);

  if (nvals == 2) {
    return writeEcEntryEcPathTyped(cIdBuffer, cIdBuffer2);
  }

  /// "Cfg.EcSetMaster(masterIndex)"
  nvals = sscanf(myarg_1, "EcSetMaster(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetMaster");
    return ecSetMaster(iValue);
  }

  /// "Cfg.EcResetMaster(masterIndex)"
  nvals = sscanf(myarg_1, "EcResetMaster(%d)", &iValue);

  if (nvals == 1) {
    return ecResetMaster(iValue);
  }

  /// "Cfg.EcAddSlave(alias,slaveBusPosition,vendorId,productCode)"
  nvals = sscanf(myarg_1,
                 "EcAddSlave(%d,%d,0x%x,0x%x)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSlave");
    return ecAddSlave(iValue, iValue2, iValue3, iValue4);
  }

  /// "Cfg.EcSlaveConfigWatchDog(slaveBusposition,watchdogDivider,
  /// watchdogIntervals)"
  nvals = sscanf(myarg_1,
                 "EcSlaveConfigWatchDog(%d,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSlaveConfigWatchDog");
    return ecSlaveConfigWatchDog(iValue, iValue2, iValue3);
  }

  /// "Cfg.EcSlaveVerify(alias,slaveBusPosition,vendorId,product1|product2,revisionNum)"
  /// Product-specific revision can be set with product:revision.
  iValue6 = 0;
  nvals = sscanf(myarg_1,
                 "EcSlaveVerify(%d,%d,0x%x,%[^,],0x%x)%n",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 cIdBuffer,
                 &iValue5,
                 &iValue6);

  if ((nvals == 5) && (myarg_1[iValue6] == '\0')) {
    ecmcEcSlaveVerifyProduct products[ECMC_EC_MAX_VERIFY_PRODUCTS];
    int productCount = 0;
    int errorCode = 0;

    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSlaveVerify");
    errorCode = parseEcVerifyProductList(cIdBuffer,
                                         iValue5,
                                         1,
                                         products,
                                         &productCount);
    if (errorCode) {
      LOGERR("%s/%s:%d: ERROR: Failed to parse Cfg.EcSlaveVerify product list \"%s\" (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             cIdBuffer,
             errorCode);
      return errorCode;
    }
    return ecVerifySlaveProducts(iValue, iValue2, iValue3, products, productCount);
  }

  /// "Cfg.EcSlaveVerify(alias,slaveBusPosition,vendorId,product1|product2)"
  /// Product-specific revision can be set with product:revision.
  iValue6 = 0;
  nvals = sscanf(myarg_1,
                 "EcSlaveVerify(%d,%d,0x%x,%[^)])%n",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 cIdBuffer,
                 &iValue6);

  if ((nvals == 4) && (myarg_1[iValue6] == '\0')) {
    ecmcEcSlaveVerifyProduct products[ECMC_EC_MAX_VERIFY_PRODUCTS];
    int productCount = 0;
    int errorCode = 0;

    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSlaveVerify");
    errorCode = parseEcVerifyProductList(cIdBuffer,
                                         0,
                                         0,
                                         products,
                                         &productCount);
    if (errorCode) {
      LOGERR("%s/%s:%d: ERROR: Failed to parse Cfg.EcSlaveVerify product list \"%s\" (0x%x).\n",
             __FILE__,
             __FUNCTION__,
             __LINE__,
             cIdBuffer,
             errorCode);
      return errorCode;
    }
    return ecVerifySlaveProducts(iValue, iValue2, iValue3, products, productCount);
  }

  /*Cfg.EcAddPdo(int nSlave,int nSyncManager,uint16_t nPdoIndex) wrong*/
  nvals = sscanf(myarg_1, "EcAddPdo(%d,%d,0x%x)", &iValue, &iValue2, &iValue3);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddPdo");
    return ecAddPdo(iValue, iValue2, iValue3);
  }

  /*Cfg.EcAddEntryComplete(
    uint16_t position,
    uint32_t vendor_id,
    uint32_t product_code,
    int      nDirection,
    uint8_t  nSyncMangerIndex,
    uint16_t nPdoIndex,
    uint16_t nEntryIndex,
    uint8_t  nEntrySubIndex,
    uint8_t  nBits,
    int      signed,
    char    *cID)*/
  nvals = sscanf(myarg_1,
                 "EcAddEntryComplete(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%d,%d,%[^)])",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5,
                 &iValue6,
                 &iValue7,
                 &iValue8,
                 &iValue9,
                 &iValue10,
                 cIdBuffer);

  if (nvals == 11) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryComplete");
    return ecAddEntryComplete(iValue,
                              iValue2,
                              iValue3,
                              iValue4,
                              iValue5,
                              iValue6,
                              iValue7,
                              iValue8,
                              iValue9,
                              cIdBuffer,
                              iValue10);
  }

  /*Cfg.EcAddEntryComplete(
      uint16_t position,
      uint32_t vendor_id,
      uint32_t product_code,
      int nDirection,
      uint8_t nSyncMangerIndex,
      uint16_t nPdoIndex,
      uint16_t nEntryIndex,
      uint8_t  nEntrySubIndex,
      uint8_t nBits,
      char *cID,
      int updateInRealtime
      )*/
  nvals = sscanf(myarg_1,
                 "EcAddEntryComplete(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%d,%[^,],%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5,
                 &iValue6,
                 &iValue7,
                 &iValue8,
                 &iValue9,
                 cIdBuffer,
                 &iValue10);

  if (nvals == 11) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryComplete");
    int ret = ecAddEntryComplete(iValue,
                                 iValue2,
                                 iValue3,
                                 iValue4,
                                 iValue5,
                                 iValue6,
                                 iValue7,
                                 iValue8,
                                 iValue9,
                                 cIdBuffer,
                                 0);

    if (ret) {
      return ret;
    }
    return ecSetEntryUpdateInRealtime(iValue, cIdBuffer, iValue10);
  }

  /*Cfg.EcAddEntryComplete(
    uint16_t position,
    uint32_t vendor_id,
    uint32_t product_code,
    int nDirection,
    uint8_t nSyncMangerIndex,
    uint16_t nPdoIndex,
    uint16_t nEntryIndex,
    uint8_t  nEntrySubIndex,
    uint8_t nBits,
    char *cID)*/
  nvals = sscanf(myarg_1,
                 "EcAddEntryComplete(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%d,%[^)])",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5,
                 &iValue6,
                 &iValue7,
                 &iValue8,
                 &iValue9,
                 cIdBuffer);

  if (nvals == 10) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryComplete");
    return ecAddEntryComplete(iValue,
                              iValue2,
                              iValue3,
                              iValue4,
                              iValue5,
                              iValue6,
                              iValue7,
                              iValue8,
                              iValue9,
                              cIdBuffer,
                              0);
  }

  // New syntax

  /*Cfg.EcAddEntryDT(
    uint16_t position,
    uint32_t vendor_id,
    uint32_t product_code,
    int      nDirection,
    uint8_t  nSyncMangerIndex,
    uint16_t nPdoIndex,
    uint16_t nEntryIndex,
    uint8_t  nEntrySubIndex,
    char    *dataType,
    char    *cID,
    int      updateInRealtime)*/
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  cIdBuffer3[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddEntryDT(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%[^,],%[^,],%d)",
                         &iValue,
                         &iValue2,
                         &iValue3,
                         &iValue4,
                         &iValue5,
                         &iValue6,
                         &iValue7,
                         &iValue8,
                         cIdBuffer,
                         cIdBuffer2,
                         &iValue9);

  if (nvals == 11) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryDT");
    return ecAddEntry(iValue,
                      iValue2,
                      iValue3,
                      iValue4,
                      iValue5,
                      iValue6,
                      iValue7,
                      iValue8,
                      cIdBuffer,
                      cIdBuffer2,
                      iValue9);
  }

  // New syntax (default update in Real time)

  /*Cfg.EcAddEntryDT(
    uint16_t position,
    uint32_t vendor_id,
    uint32_t product_code,
    int      nDirection,
    uint8_t  nSyncMangerIndex,
    uint16_t nPdoIndex,
    uint16_t nEntryIndex,
    uint8_t  nEntrySubIndex,
    char    *dataType,
    char    *cID)*/
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  cIdBuffer3[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddEntryDT(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%[^,],%[^)])",
                         &iValue,
                         &iValue2,
                         &iValue3,
                         &iValue4,
                         &iValue5,
                         &iValue6,
                         &iValue7,
                         &iValue8,
                         cIdBuffer,
                         cIdBuffer2);

  if (nvals == 10) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryDT");
    return ecAddEntry(iValue,
                      iValue2,
                      iValue3,
                      iValue4,
                      iValue5,
                      iValue6,
                      iValue7,
                      iValue8,
                      cIdBuffer,
                      cIdBuffer2,
                      1);
  }

  /* Fixed/read-only PDO mapping. */
  cIdBuffer[0] = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "EcAddEntryFixedPosDT(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%[^,],%[^,],%d,%d)",
                 &iValue, &iValue2, &iValue3, &iValue4, &iValue5,
                 &iValue6, &iValue7, &iValue8, cIdBuffer, cIdBuffer2,
                 &iValue9, &iValue10);
  if (nvals == 12) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryFixedPosDT");
    return ecAddEntryFixedPos(iValue, iValue2, iValue3, iValue4, iValue5,
                              iValue6, iValue7, iValue8, cIdBuffer,
                              cIdBuffer2, iValue9, iValue10);
  }

  cIdBuffer[0] = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "EcAddEntryFixedPosDT(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%[^,],%[^,],%d)",
                 &iValue, &iValue2, &iValue3, &iValue4, &iValue5,
                 &iValue6, &iValue7, &iValue8, cIdBuffer, cIdBuffer2,
                 &iValue9);
  if (nvals == 11) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryFixedPosDT");
    return ecAddEntryFixedPos(iValue, iValue2, iValue3, iValue4, iValue5,
                              iValue6, iValue7, iValue8, cIdBuffer,
                              cIdBuffer2, iValue9, 1);
  }

  cIdBuffer[0] = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "EcAddEntryFixedDT(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%[^,],%[^,],%d)",
                 &iValue, &iValue2, &iValue3, &iValue4, &iValue5,
                 &iValue6, &iValue7, &iValue8, cIdBuffer, cIdBuffer2,
                 &iValue9);
  if (nvals == 11) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryFixedDT");
    return ecAddEntryFixed(iValue, iValue2, iValue3, iValue4, iValue5,
                           iValue6, iValue7, iValue8, cIdBuffer, cIdBuffer2,
                           iValue9);
  }

  cIdBuffer[0] = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "EcAddEntryFixedDT(%d,0x%x,0x%x,%d,%d,0x%x,0x%x,0x%x,%[^,],%[^)])",
                 &iValue, &iValue2, &iValue3, &iValue4, &iValue5,
                 &iValue6, &iValue7, &iValue8, cIdBuffer, cIdBuffer2);
  if (nvals == 10) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryFixedDT");
    return ecAddEntryFixed(iValue, iValue2, iValue3, iValue4, iValue5,
                           iValue6, iValue7, iValue8, cIdBuffer, cIdBuffer2,
                           1);
  }

  /*Cfg.EcAddEntryAlias(
    uint16_t position,
    char    *entryIDString,
    char    *aliasIDString)*/
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddEntryAlias(%d,%[^,],%[^)])",
                         &iValue,
                         cIdBuffer,
                         cIdBuffer2);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryAlias");
    return ecAddEntryAlias(iValue, cIdBuffer, cIdBuffer2);
  }

  /*Cfg.EcAddEntryAlias(
    char    *entryPath,
    char    *aliasIDString)*/
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddEntryAlias(%[^,],%[^)])",
                         cIdBuffer,
                         cIdBuffer2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryAlias");
    return ecAddEntryAliasByPath(cIdBuffer, cIdBuffer2);
  }

  /* Cfg.EcAddEntryCyclicWrite(toEntryPath,fromEntryPath,force) */
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "EcAddEntryCyclicWrite(%[^,],%[^,],%d)",
                 cIdBuffer,
                 cIdBuffer2,
                 &iValue);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryCyclicWrite");
    return ecAddEntryCyclicWrite(cIdBuffer, cIdBuffer2, iValue);
  }

  /* Legacy form defaults to strict type checking. */
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "EcAddEntryCyclicWrite(%[^,],%[^)])",
                 cIdBuffer,
                 cIdBuffer2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddEntryCyclicWrite");
    return ecAddEntryCyclicWrite(cIdBuffer, cIdBuffer2, 0);
  }

  if (!strcmp(myarg_1, "EcReportEntryCyclicWrites()")) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcReportEntryCyclicWrites");
    return ecReportEntryCyclicWrites();
  }

/*Cfg.EcAddSimEntry(
    int position,
    char    *name)
    char    *dataType,
    uint64_t value)*/
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddSimEntry(%d,%[^,],%[^,],%" PRIu64 ")",
                         &iValue,
                         cIdBuffer,
                         cIdBuffer2,
                         &u64Value);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSimEntry");
    return ecAddSimEntry(iValue,
                         cIdBuffer,
                         cIdBuffer2,
                         u64Value);
  }

  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddSimEntry(%[^,],%[^,],%" PRIu64 ")",
                         cIdBuffer,
                         cIdBuffer2,
                         &u64Value);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSimEntry");
    return ecAddSimEntryGlobal(cIdBuffer,
                               cIdBuffer2,
                               u64Value);
  }

  cIdBuffer[0]='\0';
  nvals=sscanf(myarg_1,"EcConfigureSdoQueue(%d,%255[^,],%d,%d)",
                 &iValue,cIdBuffer,&iValue2,&iValue3);
  if (nvals==4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcConfigureSdoQueue");
    return ecConfigureSdoQueue(iValue,cIdBuffer,iValue2,iValue3);
  }

  if (strncmp(myarg_1, "EcAddStartupSdoU32SumCheck(", 27) == 0) {
    unsigned int index1, sub1, index2, sub2;
    int end = 0;
    nvals = sscanf(myarg_1, "EcAddStartupSdoU32SumCheck(%d,0x%x,0x%x,0x%x,0x%x,%d,%d)%n",
                   &iValue, &index1, &sub1, &index2, &sub2, &iValue2, &iValue3, &end);
    if (nvals != 7 || !end || myarg_1[end] ||
        index1 > 0xffff || index2 > 0xffff || sub1 > 0xff || sub2 > 0xff)
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddStartupSdoU32SumCheck");
    return ecAddStartupSdoU32SumCheck(iValue, index1, sub1, index2, sub2, iValue2, iValue3);
  }

  // Exit the IOC if startup SDO readback verification fails (default: 0).
  nvals=sscanf(myarg_1,"EcSetSdoStartupFailureFatal(%d)",&iValue);
  if (nvals==1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetSdoStartupFailureFatal");
    return ecSetSdoStartupFailureFatal(iValue);
  }

  // A byte payload at one index/subindex, not a subindex traversal.
  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1, "EcAddSdoAsyncArray(%d,0x%x,0x%x,%d,%255[^)])",
                 &iValue, &iValue2, &iValue3, &iValue4, cIdBuffer);
  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSdoAsyncArray");
    return ecAddSdoAsyncArray(iValue, iValue2, iValue3, iValue4, cIdBuffer);
  }

  /*Cfg.EcAddSdoAsync(
    uint16_t position,
    uint16_t nIndex,
    uint8_t  nSubIndex,
    char    *dataType,
    char    *cID)*/
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddSdoAsync(%d,0x%x,0x%x,%[^,],%[^)])",
                         &iValue,
                         &iValue2,
                         &iValue3,
                         cIdBuffer,
                         cIdBuffer2);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSdoAsync");
    return ecAddSdoAsync(iValue,
                         iValue2,
                         iValue3,
                         cIdBuffer,
                         cIdBuffer2);
  }

  /*Cfg.EcAddMemMapDT(
      char *startEntryIDString,  (ec0.s1.AI1)
      size_t byteSize,
      int direction,
      char *dataType,            (S32)
      char *memMapIDString       (ec0.s1.CH1_ARRAY)
      )*/

  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  cIdBuffer3[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddMemMapDT(%[^,],%d,%d,%[^,],%[^)])",
                         cIdBuffer,
                         &iValue2,
                         &iValue3,
                         cIdBuffer2,
                         cIdBuffer3);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddMemMapDT");
    return ecAddMemMapDT(cIdBuffer, (size_t)iValue2, iValue3,
                         cIdBuffer2, cIdBuffer3);
  }

  /*Cfg.EcAddMemMap(
      uint16_t startEntryBusPosition,
      char *startEntryIDString,
      size_t byteSize,
      int direction,
      char *memMapIDString
      )*/
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  cIdBuffer3[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddMemMap(%d,%[^,],%d,%d,%[^)])",
                         &iValue,
                         cIdBuffer,
                         &iValue2,
                         &iValue3,
                         cIdBuffer2);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddMemMap");
    return ecAddMemMap(iValue, cIdBuffer, (size_t)iValue2, iValue3,
                       cIdBuffer2);
  }

  /*Cfg.EcAddDataDT(
        char *startEntryIDString,  (ec0.s1.AI1)
        size_t   entryByteOffset,   byte offset from startEntry
        size_t   entryBitOffset,    bit offset
        int direction,
        char *dataType,            (S32)
        char *memMapIDString       (ec0.s1.CH1_ARRAY)
        )*/
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  cIdBuffer3[0] = '\0';
  nvals         = sscanf(myarg_1,
                         "EcAddDataDT(%[^,],%d,%d,%d,%[^,],%[^)])",
                         cIdBuffer,
                         &iValue2,
                         &iValue3,
                         &iValue4,
                         cIdBuffer2,
                         cIdBuffer3);

  if (nvals == 6) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddDataDT");
    return ecAddDataDT(cIdBuffer, (size_t)iValue2,
                       (size_t)iValue3, iValue4,
                       cIdBuffer2, cIdBuffer3);
  }

  /*Cfg.EcSlaveConfigDC(
      int slave_bus_position,
      uint16_t assign_activate,
      uint32_t sync0_cycle,
      int32_t sync0_shift,
      uint32_t sync1_cycle,
      int32_t sync1_shift )*/
  nvals = sscanf(myarg_1,
                 "EcSlaveConfigDC(%d,0x%x,%d,%d,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5,
                 &iValue6);

  if (nvals == 6) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSlaveConfigDC");
    return ecSlaveConfigDC(iValue, iValue2, iValue3, iValue4, iValue5,
                           iValue6);
  }

  /* Cfg.EcSetSlaveTimingOverride(slave_position, direction,
     cycle_offset, event_offset_ns, uncertainty_ns)
     direction: 1=output, 2=input */
  nvals = sscanf(myarg_1,
                 "EcSetSlaveTimingOverride(%d,%d,%d,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);
  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetSlaveTimingOverride");
    return ecSetSlaveTimingOverride(iValue, iValue2, iValue3, iValue4,
                                    iValue5);
  }

  /* Cfg.EcSetSlaveTimingSource(slave_position, direction, source)
     direction: 1=output, 2=input
     source: 0=cycle-only, 1=SYNC0, 2=SYNC1 */
  nvals = sscanf(myarg_1,
                 "EcSetSlaveTimingSource(%d,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3);
  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetSlaveTimingSource");
    return ecSetSlaveTimingSource(iValue, iValue2, iValue3);
  }

  /* Cfg.EcSetSlaveTimingUpdateDivisor(slave_position, direction, divisor)
     direction: 1=output, 2=input; divisor >= 1 */
  nvals = sscanf(myarg_1,
                 "EcSetSlaveTimingUpdateDivisor(%d,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3);
  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetSlaveTimingUpdateDivisor");
    if (iValue3 < 1) {
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    }
    return ecSetSlaveTimingUpdateDivisor(iValue, iValue2,
                                         (uint32_t)iValue3);
  }

  /* Link a 32/64-bit DC timestamp PDO to an input or output endpoint. */
  nvals = sscanf(myarg_1,
                 "EcLinkSlaveTimingTimestamp(%d,%d,%[^,],%d,%d)",
                 &iValue,
                 &iValue2,
                 cIdBuffer,
                 &iValue3,
                 &iValue4);
  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcLinkSlaveTimingTimestamp");
    return ecLinkSlaveTimingTimestamp(iValue, iValue2, cIdBuffer, iValue3,
                                      iValue4);
  }

  /*Cfg.EcSelectReferenceDC(
      int master_index,
      int slave_bus_position)
      */
  nvals = sscanf(myarg_1, "EcSelectReferenceDC(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSelectReferenceDC");
    return ecSelectReferenceDC(iValue, iValue2);
  }

  /*Cfg.EcUseClockRealtime(int useClcRT)*/
  nvals = sscanf(myarg_1, "EcUseClockRealtime(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcUseClockRealtime");
    return ecUseClockRealtime(iValue);
  }

  /*Cfg.EcSetEntryUpdateInRealtime(
      uint16_t slavePosition,
      char *entryIDString,
      int updateInRealtime
      );
      */
  nvals = sscanf(myarg_1,
                 "EcSetEntryUpdateInRealtime(%d,%[^,],%d)",
                 &iValue,
                 cIdBuffer,
                 &iValue2);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetEntryUpdateInRealtime");
    return ecSetEntryUpdateInRealtime(iValue, cIdBuffer, iValue2);
  }

  /*Cfg.EcResetError()*/
  if (0 == strcmp(myarg_1, "EcResetError()")) {
    return ecResetError();
  }

  /*Cfg.EcAddSyncManager(int nSlave,ec_direction_t nDirection,
  uint8_t nSyncMangerIndex)*/
  nvals = sscanf(myarg_1,
                 "EcAddSyncManager(%d,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSyncManager");
    return ecAddSyncManager(iValue, iValue2, iValue3);
  }

  /*Cfg.EcAddSdo(uint16_t slave_position,uint16_t sdo_index,
  uint8_t sdo_subindex,uint32_t value,int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcAddSdo(%d,0x%x,0x%x,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSdo");
    return ecAddSdo(iValue, iValue2, iValue3, iValue4, iValue5);
  }

  /*Cfg.EcAddSdo(uint16_t slave_position,uint16_t sdo_index,
  uint8_t sdo_subindex,uint32_t value,int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcAddSdo(%d,0x%x,0x%x,0x%x,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSdo");
    return ecAddSdo(iValue, iValue2, iValue3, iValue4, iValue5);
  }

  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';

  /*Cfg.EcAddSdoDT(uint16_t slave_position,uint16_t sdo_index,
  uint8_t sdo_subindex,char* value, char* datatype)*/
  nvals = sscanf(myarg_1,
                 "EcAddSdoDT(%d,0x%x,0x%x,%[^,],%[^)])",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 cIdBuffer,
                 cIdBuffer2);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSdoDT");
    return ecAddSdoDT(iValue, iValue2, iValue3, cIdBuffer, cIdBuffer2);
  }

  /*Cfg.EcAddSdoComplete(uint16_t slave_position,uint16_t sdo_index,
  ,const char* values,int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcAddSdoComplete(%d,0x%x,%[^,],%d)",
                 &iValue,
                 &iValue2,
                 &cIdBuffer[0],
                 &iValue3);

  if (nvals == 4) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSdoComplete");
    return ecAddSdoComplete(iValue, iValue2, cIdBuffer, iValue3);
  }


  /*Cfg.EcAddSdoBuffer(uint16_t slave_position,uint16_t sdo_index,
  ,const char* values,int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcAddSdoBuffer(%d,0x%x,0x%x,%[^,],%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &cIdBuffer[0],
                 &iValue4);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddSdoBuffer");
    return ecAddSdoBuffer(iValue, iValue2, iValue3, cIdBuffer, iValue4);
  }

  /*Cfg.EcWriteSdo(uint16_t slave_position,uint16_t sdo_index,
  uint8_t sdo_subindex,uint32_t value,int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcWriteSdo(%d,0x%x,0x%x,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcWriteSdo");
    return ecWriteSdo(iValue, iValue2, iValue3, iValue4, iValue5);
  }

  /*Cfg.EcWriteSdo(uint16_t slave_position,uint16_t sdo_index,
  uint8_t sdo_subindex,uint32_t value,int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcWriteSdo(%d,0x%x,0x%x,0x%x,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcWriteSdo");
    return ecWriteSdo(iValue, iValue2, iValue3, iValue4, iValue5);
  }

  /*Cfg.EcVerifySdo(uint16_t slave_position,uint16_t sdo_index,
  uint8_t sdo_subindex,uint32_t value,int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcVerifySdo(%d,0x%x,0x%x,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcVerifySdo");
    return ecVerifySdo(iValue, iValue2, iValue3, iValue4, iValue5);
  }

  /*Cfg.EcVerifySdo(uint16_t slave_position,uint16_t sdo_index,
  uint8_t sdo_subindex,uint32_t value,int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcVerifySdo(%d,0x%x,0x%x,0x%x,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcVerifySdo");
    return ecVerifySdo(iValue, iValue2, iValue3, iValue4, iValue5);
  }

  uint64_t uint64Value = 0;

  /*EcWriteSoE(uint16_t  slavePosition,
              uint8_t   driveNo,
              uint16_t  idn,
              size_t    byteSize,
              uint64_t  value)*/
  nvals = sscanf(myarg_1,
                 "EcWriteSoE(%d,%d,%d,%d,%" SCNu64 ")",
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5,
                 &uint64Value);

  if (nvals == 5) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcWriteSoE");
    if (iValue5 <= 0 || (size_t)iValue5 > sizeof(uint64Value)) {
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    }
    return ecWriteSoE(iValue2, iValue3, iValue4, iValue5,
                      (uint8_t *)(&uint64Value));
  }

  /*Cfg.EcApplyConfig(int nMasterIndex)*/
  nvals = sscanf(myarg_1, "EcApplyConfig(%d)", &iValue);

  if (nvals == 1) {
    if (appModeStat == ECMC_MODE_RUNTIME) {
      LOGWARNING("%s/%s:%d: WARNING: Cfg.EcApplyConfig(%d) ignored in runtime.\n",
              __FILE__,
              __FUNCTION__,
              __LINE__,
              iValue);
      return 0;
    }
    return ecApplyConfig(iValue);
  }

  /*Cfg.EcApplyConfig()*/
  if (0 == strcmp(myarg_1, "EcApplyConfig()")) {
    if (appModeStat == ECMC_MODE_RUNTIME) {
      LOGWARNING("%s/%s:%d: WARNING: Cfg.EcApplyConfig() ignored in runtime.\n",
              __FILE__,
              __FUNCTION__,
              __LINE__);
      return 0;
    }
    return ecApplyConfig(-1);
  }

  /*Cfg.EcSetDiagnostics(int nDiagnostics)*/
  nvals = sscanf(myarg_1, "EcSetDiagnostics(%d)", &iValue);

  if (nvals == 1) {
    return ecSetDiagnostics(iValue);
  }

  /*Cfg.EcSetPortWiringCheckEnable(int enable)*/
  nvals = sscanf(myarg_1, "EcSetPortWiringCheckEnable(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetPortWiringCheckEnable");
    return ecSetPortWiringCheckEnable(iValue);
  }

  /*Cfg.EcSetSlavePortWiringCheckEnable(int slavepos, int enable)*/
  nvals = sscanf(myarg_1, "EcSetSlavePortWiringCheckEnable(%d,%d)",
                 &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetSlavePortWiringCheckEnable");
    return ecSetSlavePortWiringCheckEnable(iValue, iValue2);
  }

  /*Cfg.EcEnablePrintouts(int enable)*/
  nvals = sscanf(myarg_1, "EcEnablePrintouts(%d)", &iValue);

  if (nvals == 1) {
    return ecEnablePrintouts(iValue);
  }

  /*Cfg.EcSetSlaveNeedSDOSettings(int slavepos, int enable)*/
  nvals = sscanf(myarg_1, "EcSetSlaveNeedSDOSettings(%d,%d,%d)", &iValue, &iValue2, &iValue3);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetSlaveNeedSDOSettings");
    return ecSetSlaveNeedSDOSettings(iValue,iValue2,iValue3);
  }

  /*Cfg.EcSetSlaveSDOSettingsDone(int slavepos, int done)*/
  nvals = sscanf(myarg_1, "EcSetSlaveSDOSettingsDone(%d,%d,%d)", &iValue, &iValue2, &iValue3);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetSlaveSDOSettingsDone");
    return ecSetSlaveSDOSettingsDone(iValue,iValue2,iValue3);
  }

  /*Cfg.EcSetSlaveEnableSDOCheck(int slavepos, int done)*/
  nvals = sscanf(myarg_1, "EcSetSlaveEnableSDOCheck(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetSlaveEnableSDOCheck");
    return ecSetSlaveEnableSDOCheck(iValue,iValue2);
  }

  /*Cfg.EcSetDomainFailedCyclesLimit(int nCycles)*/
  nvals = sscanf(myarg_1, "EcSetDomainFailedCyclesLimit(%d)", &iValue);

  if (nvals == 1) {
    return ecSetDomainFailedCyclesLimit(iValue);
  }

  /*Cfg.EcAddDomain(int nCycles,int offset)*/
  nvals = sscanf(myarg_1, "EcAddDomain(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcAddDomain");
    return ecAddDomain(iValue, iValue2);
  }

  /*Cfg.EcSetDomainAllowOffline(int allow)*/
  nvals = sscanf(myarg_1,
                 "EcSetDomainAllowOffline(%d)",
                 &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetDomainAllowOffline");
    return ecSetDomAllowOffline(iValue);
  }

  /*Cfg.EcSetAllowOffline(int allow)*/
  nvals = sscanf(myarg_1,
                 "EcSetAllowOffline(%d)",
                 &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("EcSetAllowOffline");
    return ecSetEcAllowOffline(iValue);
  }

  /*Cfg.EcSetDelayECOkAtStartup(int nCycles)*/
  nvals = sscanf(myarg_1, "EcSetDelayECOkAtStartup(%d)", &iValue);

  if (nvals == 1) {
    if (appModeStat == ECMC_MODE_RUNTIME) {
      LOGWARNING("%s/%s:%d: WARNING: Cfg.EcSetDelayECOkAtStartup(%d) ignored in runtime.\n",
              __FILE__,
              __FUNCTION__,
              __LINE__,
              iValue);
      return 0;
    }
    return ecSetDelayECOkAtStartup(iValue);
  }

  parse_cfg_axis_commands:

  if (cfgFastSetAxisEnc) {
    goto parse_cfg_setaxisenc;
  }

  if (cfgFastSetAxisCntrl) {
    goto parse_cfg_setaxiscntrl;
  }

  if (cfgFastSetAxisMon) {
    goto parse_cfg_setaxismon;
  }

  if (cfgFastSetAxisDrv) {
    goto parse_cfg_setaxisdrv;
  }

  /*int Cfg.SetAxisJogVel(int traj_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisJogVel(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisJogVel(iValue, dValue);
  }

  /*int Cfg.SetAxisEnableAlarmAtHardLimits(int axis_no, int nEnable);*/
  nvals = sscanf(myarg_1,
                 "SetAxisEnableAlarmAtHardLimits(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisEnableAlarmAtHardLimits(iValue, iValue2);
  }

  /*int Cfg.SetAxisAutoEnableTimeout(int axis_no, double timeS);*/
  nvals = sscanf(myarg_1,
                 "SetAxisAutoEnableTimeout(%d,%lf)",
                 &iValue,
                 &dValue);

  if (nvals == 2) {
    return setAxisAutoEnableTimeout(iValue, dValue);
  }

  /*int Cfg.SetAxisAutoExecuteOnTargetPos(int axis_no, int enable);*/
  nvals = sscanf(myarg_1, "SetAxisAutoExec(%d,%d)", &iValue, &iValue2);
  if (nvals == 2) {
    return setAxisAutoExecuteOnTargetPos(iValue, iValue2);
  }

  nvals = sscanf(myarg_1, "SetAxisAutoExecuteOnTargetPos(%d,%d)", &iValue, &iValue2);
  if (nvals == 2) {
    return setAxisAutoExecuteOnTargetPos(iValue, iValue2);
  }

  /*int Cfg.SetAxisEnableAutoEnable(int axis_no, int enable);*/
  nvals = sscanf(myarg_1,
                 "SetAxisEnableAutoEnable(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisEnableAutoEnable(iValue, iValue2);
  }

  /*int Cfg.SetAxisAutoDisableAfterTime(int axis_no, double timeS);*/
  nvals = sscanf(myarg_1,
                 "SetAxisAutoDisableAfterTime(%d,%lf)",
                 &iValue,
                 &dValue);

  if (nvals == 2) {
    return setAxisAutoDisableAfterTime(iValue, dValue);
  }

  /*int Cfg.SetAxisEnableAutoDisable(int axis_no, int enable);*/
  nvals = sscanf(myarg_1,
                 "SetAxisEnableAutoDisable(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisEnableAutoDisable(iValue, iValue2);
  }

  /*int Cfg.SetAxisAutoDisableAtTgtLtch(int axis_no, int enable);*/
  nvals = sscanf(myarg_1,
                 "SetAxisAutoDisableAtTgtLtch(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisAutoDisableAtTgtLtch(iValue, iValue2);
  }

  /*int Cfg.SetAxisEmergDeceleration(int traj_no, double value);*/
  nvals =
    sscanf(myarg_1, "SetAxisEmergDeceleration(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisEmergDeceleration(iValue, dValue);
  }

  /*int Cfg.SetAxisTrajSourceType(int axis_no, int nValue);*/
  nvals = sscanf(myarg_1, "SetAxisTrajSourceType(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisTrajSource(iValue, iValue2);
  }

parse_cfg_setaxisenc:
  if (!strncmp(myarg_1, "SetAxisEnc", 10) ||
      !strncmp(myarg_1, "AddAxisEnc", 10) ||
      !strncmp(myarg_1, "SelectAxisEnc", 13) ||
      !strncmp(myarg_1, "LoadAxisEncLookupTable", 22) ||
      !strncmp(myarg_1, "CreateMasterSlaveSM", 19) ||
      !strncmp(myarg_1, "SetMstSlvAtTgtTimeout", 21)) {
    /*int Cfg.SetAxisEncSourceType(int axis_no, int nValue);*/
    nvals = sscanf(myarg_1, "SetAxisEncSourceType(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisEncSource(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncScaleNum(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisEncScaleNum(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisEncScaleNum(iValue, dValue);
    }

    /*int Cfg.SetAxisEncScaleDenom(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisEncScaleDenom(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisEncScaleDenom(iValue, dValue);
    }

    /*int Cfg.SetAxisEncBits(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisEncBits(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisEncBits(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncAbsBits(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisEncAbsBits(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisEncAbsBits(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncRawMask(int axis_no, int rawMask);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncRawMask(%d,%" PRIx64 ")",
                   &iValue,
                   &u64Value);

    if (nvals == 2) {
      return setAxisEncRawMask(iValue, u64Value);
    }

    /*int Cfg.SetAxisEncType(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisEncType(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisEncType(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncOffset(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisEncOffset(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisEncOffset(iValue, dValue);
    }

    /*int Cfg.SetAxisEncRefToOtherEncAtStartup(int axis_no, enc_ref);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncRefToOtherEncAtStartup(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisEncRefToOtherEncAtStartup(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncDelayCyclesAndEnable(int axis_no, double cycles, int enable);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncDelayCyclesAndEnable(%d,%lf,%d)",
                   &iValue,
                   &dValue,
                   &iValue2);

    if (nvals == 3) {
      return setAxisEncDelayCyclesAndEnable(iValue,dValue,iValue2);
    }

    /*int Cfg.SetAxisEncDelayCompTime(int axis_no, double cycles);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncDelayCompTime(%d,%lf)",
                   &iValue,
                   &dValue);

    if (nvals == 2) {
      return setAxisEncDelayCompTime(iValue, dValue);
    }

    /*int Cfg.SetAxisEncDelayCompEnable(int axis_no, int enable);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncDelayCompEnable(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisEncDelayCompEnable(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncEnableRefAtHome(int axis_no, int enbale);*/
    nvals =
      sscanf(myarg_1, "SetAxisEncEnableRefAtHome(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisEncEnableRefAtHome(iValue, iValue2);
    }

    /*int Cfg.AddAxisEnc(int axis_no);*/
    nvals = sscanf(myarg_1, "AddAxisEnc(%d)", &iValue);

    if (nvals == 1) {
      RETURN_ERROR_IF_RUNTIME_CFG_CMD("AddAxisEnc");
      return addAxisEnc(iValue);
    }

    /*int Cfg.SelectAxisEncPrimary(int axis_no, int encIndex);*/
    nvals = sscanf(myarg_1, "SelectAxisEncPrimary(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return selectAxisEncPrimary(iValue, iValue2);
    }

    /*int Cfg.SelectAxisEncCSPDrv(int axis_no, int encIndex);*/
    nvals = sscanf(myarg_1, "SelectAxisEncCSPDrv(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      RETURN_ERROR_IF_RUNTIME_CFG_CMD("SelectAxisEncCSPDrv");
      return selectAxisEncCSPDrv(iValue, iValue2);
    }

    /*int Cfg.SelectAxisEncConfig(int axis_no, int encIndex);*/
    nvals = sscanf(myarg_1, "SelectAxisEncConfig(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return selectAxisEncConfig(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncMaxDiffToPrimEnc(int axis_no, double  max_diff);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncMaxDiffToPrimEnc(%d,%lf)",
                   &iValue,
                   &dValue);

    if (nvals == 2) {
      return setAxisEncMaxDiffToPrimEnc(iValue, dValue);
    }


    /*int createMasterSlaveSM(int index, const char *name, const char *masterGrpName, const char* slaveGrpName);*/

    cIdBuffer[0] =  '\0';
    cIdBuffer2[0] = '\0';
    cIdBuffer3[0] = '\0';

    nvals = sscanf(myarg_1, "CreateMasterSlaveSM(%d,%[^,],%[^,],%[^,],%d,%d)", &iValue, 
                                                                         cIdBuffer,
                                                                         cIdBuffer2,
                                                                         cIdBuffer3,
                                                                         &iValue2,
                                                                         &iValue3);

    if (nvals == 6) {
      RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateMasterSlaveSM");
      return createMasterSlaveSM(iValue , cIdBuffer,cIdBuffer2,cIdBuffer3,iValue2,iValue3);
    }

    /*int Cfg.SetMstSlvAtTgtTimeout(int smIndex, double timeoutS);*/
    nvals = sscanf(myarg_1, "SetMstSlvAtTgtTimeout(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetMstSlvAtTgtTimeout");
      return setMasterSlaveSMMasterAtTargetTimeout(iValue, dValue);
    }

    /*int Cfg.LoadAxisEncLookupTable(int axis_no, char *filename); */
    cExprBuffer[0] = '\0';
    nvals = sscanf(myarg_1, "LoadAxisEncLookupTable(%d,%[^)])", &iValue, cExprBuffer);

    if (nvals == 2) {
      RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadAxisEncLookupTable");
      return loadAxisEncLookupTable(iValue , cExprBuffer);
    }

    /*int Cfg.SetAxisEncLookupTableEnable(int axis_no, int enable);*/
    nvals = sscanf(myarg_1, "SetAxisEncLookupTableEnable(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisEncLookupTableEnable(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncLookupTableRange(int axis_no, double range);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncLookupTableRange(%d,%lf)",
                   &iValue,
                   &dValue);

    if (nvals == 2) {
      return setAxisEncLookupTableRange(iValue, dValue);
    }

    /*int Cfg.SetAxisEncLookupTableScale(int axis_no, double scale);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncLookupTableScale(%d,%lf)",
                   &iValue,
                   &dValue);

    if (nvals == 2) {
      return setAxisEncLookupTableScale(iValue, dValue);
    }

  }

parse_cfg_setaxiscntrl:
  if (!strncmp(myarg_1, "SetAxisCntrl", 12)) {
    /*int Cfg.SetAxisCntrlKp(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlKp(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlKp(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlKi(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlKi(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlKi(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlKd(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlKd(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlKd(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlKff(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlKff(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlKff(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlResetIAtRmp(int axis_no, int enable);*/
    nvals = sscanf(myarg_1,
                   "SetAxisCntrlResetIAtRmp(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisCntrlResetIAtRmp(iValue, iValue2);
    }

    /*int Cfg.SetAxisCntrlFreezeIAtRmp(int axis_no, int enable);*/
    nvals = sscanf(myarg_1,
                   "SetAxisCntrlFreezeIAtRmp(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisCntrlFreezeIAtRmp(iValue, iValue2);
    }

    /*int Cfg.SetAxisCntrlDeadband(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlDeadband(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlDeadband(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlDeadbandTime(int axis_no, double value);*/
    nvals =
      sscanf(myarg_1, "SetAxisCntrlDeadbandTime(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisCntrlDeadbandTime(iValue, iValue2);
    }

    /*int Cfg.SetAxisCntrlInnerParams(axis_no, kp, ki, kd, tol);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlInnerParams(%d,%lf,%lf,%lf,%lf)",
                   &iValue,
                   &dValue,
                   &dValue2,
                   &dValue3,
                   &dValue4);

    if (nvals == 5) {
      return setAxisCntrlInnerParams(iValue, dValue, dValue2, dValue3, dValue4);
    }

    /*int Cfg.SetAxisCntrlInnerKp(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlInnerKp(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlInnerKp(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlInnerKi(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlInnerKi(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlInnerKi(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlInnerKd(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlInnerKd(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlInnerKd(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlInnerTol(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlInnerTol(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlInnerTol(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlOutHL(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlOutHL(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlOutHL(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlOutLL(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlOutLL(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlOutLL(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlIPartHL(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlIPartHL(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlIpartHL(iValue, dValue);
    }

    /*int Cfg.SetAxisCntrlIPartLL(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisCntrlIPartLL(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisCntrlIpartLL(iValue, dValue);
    }

    if (cfgFastSetAxisCntrl) {
      return 0;
    }
  }

  /*int Cfg.SetAxisSoftLimitPosBwd(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisSoftLimitPosBwd(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisSoftLimitPosBwd(iValue, dValue);
  }

  /*int Cfg.SetAxisEnableSoftLimitBwd(int axis_no, double value);*/
  nvals =
    sscanf(myarg_1, "SetAxisEnableSoftLimitBwd(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisEnableSoftLimitBwd(iValue, iValue2);
  }

  /*int Cfg.SetAxisSoftLimitPosFwd(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisSoftLimitPosFwd(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisSoftLimitPosFwd(iValue, dValue);
  }

  /*int Cfg.SetAxisEnableSoftLimitFwd(int axis_no, int value);*/
  nvals =
    sscanf(myarg_1, "SetAxisEnableSoftLimitFwd(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisEnableSoftLimitFwd(iValue, iValue2);
  }

  /*int Cfg.SetAxisEnableAlarmAtSoftLimit(int axis_no, int value);*/
  nvals =
    sscanf(myarg_1, "SetAxisEnableAlarmAtSoftLimit(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisEnableAlarmAtSoftLimit(iValue, iValue2);
  }

  nvals = sscanf(myarg_1, "SetAxisIgnoreDisabledMotionCommands(%d,%d)", &iValue, &iValue2);
  if (nvals == 2) return setAxisIgnoreDisabledMotionCommands(iValue, iValue2);

  /*int Cfg.SetAxisEnableMotionFunctions(int axis_no,
                                         int enablePos,
                                         int enableConstVelo,
                                         int enableHome);*/
  nvals =
    sscanf(myarg_1, "SetAxisEnableMotionFunctions(%d,%d,%d,%d)",
           &iValue, &iValue2, &iValue3, &iValue4);

  if (nvals == 4) {
    return setAxisEnableMotionFunctions(iValue, iValue2, iValue3, iValue4);
  }

  /*int Cfg.SetAxisEnablePos(int axis_no, int value);*/
  nvals = sscanf(myarg_1, "SetAxisEnablePos(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisEnablePos(iValue, iValue2);
  }

  /*int Cfg.SetAxisEnableConstVel(int axis_no, int value);*/
  nvals = sscanf(myarg_1, "SetAxisEnableConstVel(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisEnableConstVel(iValue, iValue2);
  }

  /*int Cfg.SetAxisEnableHome(int axis_no, int value);*/
  nvals = sscanf(myarg_1, "SetAxisEnableHome(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisEnableHome(iValue, iValue2);
  }

  /*int Cfg.SetAxisEnableAtStartup(int axis_no, int value);*/
  nvals =
    sscanf(myarg_1, "SetAxisEnableAtStartup(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisEnableAtStartup(iValue, iValue2);
  }

parse_cfg_setaxismon:
  if (!strncmp(myarg_1, "SetAxisMon", 10)) {
    /*int Cfg.SetAxisMonEnableEncsDiff(int axis_no, int enable);*/
    nvals =
      sscanf(myarg_1, "SetAxisMonEnableEncsDiff(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisEnableCheckEncsDiff(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonAtTargetTol(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisMonAtTargetTol(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisMonAtTargetTol(iValue, dValue);
    }

    /*int Cfg.SetAxisMonAtTargetTime(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisMonAtTargetTime(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisMonAtTargetTime(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonSlvCtrlDbTol(int axis_no, double value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonSlvCtrlDbTol(%d,%lf)",
                   &iValue,
                   &dValue);

    if (nvals == 2) {
      return setAxisMonSlvCtrlDbTol(iValue, dValue);
    }

    /*int Cfg.SetAxisMonSlvCtrlDbTime(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonSlvCtrlDbTime(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonSlvCtrlDbTime(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonEnableAtTargetMon(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonEnableAtTargetMon(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableAtTargetMon(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonEnableStallMon(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisMonEnableStallMon(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableStallMon(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonStallTimeFactor(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisMonStallTimeFactor(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisMonStallTimeFactor(iValue, dValue);
    }

    /*int Cfg.SetAxisMonStallMinTimeOut(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisMonStallMinTimeOut(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisMonStallMinTimeOut(iValue, dValue);
    }

    /*int Cfg.SetAxisMonPosLagTol(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisMonPosLagTol(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisMonPosLagTol(iValue, dValue);
    }

    /*int Cfg.SetAxisMonPosLagTime(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisMonPosLagTime(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisMonPosLagTime(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonEnableLagMon(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisMonEnableLagMon(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableLagMon(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonMaxVel(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisMonMaxVel(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisMonMaxVel(iValue, dValue);
    }

    /*int Cfg.SetAxisMonEnableMaxVel(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisMonEnableMaxVel(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableMaxVel(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonMaxVelDriveILDelay(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonMaxVelDriveILDelay(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonMaxVelDriveILDelay(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonMaxVelTrajILDelay(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonMaxVelTrajILDelay(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonMaxVelTrajILDelay(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonEnableExtHWInterlock(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonEnableExtHWInterlock(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableExternalInterlock(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonExtHWInterlockPolarity(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonExtHWInterlockPolarity(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonExtHWInterlockPolarity(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonExtILPol(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonExtILPol(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonExtHWInterlockPolarity(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonEnableAnalogInterlock(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonEnableAnalogInterlock(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableAnalogInterlock(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonEnAnIL(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonEnAnIL(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableAnalogInterlock(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonAnalogInterlockPolarity(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonAnalogInterlockPolarity(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonAnalogInterlockPolarity(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonAnILPol(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonAnILPol(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonAnalogInterlockPolarity(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonAnalogInterlockRawLimit(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonAnalogInterlockRawLimit(%d,%lf)",
                   &iValue,
                   &dValue);

    if (nvals == 2) {
      return setAxisMonAnalogInterlockRawLimit(iValue, dValue);
    }

    /*int Cfg.SetAxisMonAnILRawLim(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonAnILRawLim(%d,%lf)",
                   &iValue,
                   &dValue);

    if (nvals == 2) {
      return setAxisMonAnalogInterlockRawLimit(iValue, dValue);
    }

    /*int Cfg.SetAxisMonLimitBwdPolarity(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonLimitBwdPolarity(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonLimitBwdPolarity(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonLimitFwdPolarity(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonLimitFwdPolarity(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonLimitFwdPolarity(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonHomeSwitchPolarity(int axisIndex, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonHomeSwitchPolarity(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonHomeSwitchPolarity(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonEnableCntrlOutHLMon(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonEnableCntrlOutHLMon(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableCntrlOutHLMon(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonEnableVelocityDiff(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonEnableVelocityDiff(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonEnableVelocityDiff(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonVelDiffTrajILDelay(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonVelDiffTrajILDelay(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonVelDiffTrajILDelay(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonVelDiffDriveILDelay(int axis_no, int value);*/
    nvals = sscanf(myarg_1,
                   "SetAxisMonVelDiffDriveILDelay(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisMonVelDiffDriveILDelay(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonVelDiffTol(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisMonVelDiffTol(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisMonVelDiffTol(iValue, dValue);
    }

    /*int Cfg.SetAxisMonCntrlOutHL(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisMonCntrlOutHL(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisMonCntrlOutHL(iValue, dValue);
    }

    /*int Cfg.SetAxisMonLatchLimit(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisMonLatchLimit(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisMonLatchLimit(iValue, iValue2);
    }

    /*int Cfg.SetAxisMonStopAtAnyLimit(int axis_no, int value);*/
    nvals = sscanf(myarg_1, "SetAxisMonStopAtAnyLimit(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisMonStopAtAnyLimit(iValue, iValue2);
    }

    if (cfgFastSetAxisMon) {
      return 0;
    }
  }

  /*int Cfg.SetAxisLimitSwitchBwdPLCOverride(int axis_no, int value);*/
  nvals = sscanf(myarg_1, "SetAxisLimitSwitchBwdPLCOverride(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisLimitSwitchBwdPLCOverride(iValue, iValue2);
  }

  /*int Cfg.SetAxisLimitSwitchFwdPLCOverride(int axis_no, int value);*/
  nvals = sscanf(myarg_1, "SetAxisLimitSwitchFwdPLCOverride(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisLimitSwitchFwdPLCOverride(iValue, iValue2);
  }

  /*int Cfg.SetAxisHomeSwitchPLCOverride(int axis_no, int value);*/
  nvals = sscanf(myarg_1, "SetAxisHomeSwitchPLCOverride(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisHomeSwitchPLCOverride(iValue, iValue2);
  }

  /*int Cfg.SetAxisHomeSwitchEnable(int axis_no, int value);*/
  nvals = sscanf(myarg_1, "SetAxisHomeSwitchEnable(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisHomeSwitchEnable(iValue, iValue2);
  }
  
parse_cfg_setaxisdrv:
  if (!strncmp(myarg_1, "SetAxisDrv", 10) ||
      !strncmp(myarg_1, "LoadAxisDrvLookupTable", 22)) {
    cExprBuffer[0] = '\0';
    nvals = sscanf(myarg_1, "LoadAxisDrvLookupTable(%d,%[^)])", &iValue, cExprBuffer);
    if (nvals == 2) {
      RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadAxisDrvLookupTable");
      return loadAxisDrvLookupTable(iValue, cExprBuffer);
    }

    nvals = sscanf(myarg_1, "SetAxisDrvLookupTableEnable(%d,%d)", &iValue, &iValue2);
    if (nvals == 2) {
      return setAxisDrvLookupTableEnable(iValue, iValue2);
    }

    nvals = sscanf(myarg_1, "SetAxisDrvLookupTableRange(%d,%lf)", &iValue, &dValue);
    if (nvals == 2) {
      return setAxisDrvLookupTableRange(iValue, dValue);
    }

    nvals = sscanf(myarg_1, "SetAxisDrvLookupTableScale(%d,%lf)", &iValue, &dValue);
    if (nvals == 2) {
      return setAxisDrvLookupTableScale(iValue, dValue);
    }

    /*int Cfg.SetAxisDrvScaleNum(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisDrvScaleNum(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisDrvScaleNum(iValue, dValue);
    }

    /*int Cfg.SetAxisDrvScaleDenom(int axis_no, double value);*/
    nvals = sscanf(myarg_1, "SetAxisDrvScaleDenom(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisDrvScaleDenom(iValue, dValue);
    }

    /*int Cfg.SetAxisDrvVelSetOffsetRaw(int axis_no, double value);*/
    nvals =
      sscanf(myarg_1, "SetAxisDrvVelSetOffsetRaw(%d,%lf)", &iValue, &dValue);

    if (nvals == 2) {
      return setAxisDrvVelSetOffsetRaw(iValue, dValue);
    }

    /*int Cfg.SetAxisDrvBrakeEnable(int axis_no, int enable);*/
    nvals = sscanf(myarg_1, "SetAxisDrvBrakeEnable(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      return setAxisDrvBrakeEnable(iValue, iValue2);
    }

    /*int Cfg.SetAxisDrvBrakeOpenDelayTime(int axis_no, int delayTime);*/
    nvals = sscanf(myarg_1,
                   "SetAxisDrvBrakeOpenDelayTime(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisDrvBrakeOpenDelayTime(iValue, iValue2);
    }

    /*int Cfg.SetAxisDrvBrakeCloseAheadTime(int axis_no, int aheadTime);*/
    nvals = sscanf(myarg_1,
                   "SetAxisDrvBrakeCloseAheadTime(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisDrvBrakeCloseAheadTime(iValue, iValue2);
    }

    /*int Cfg.SetAxisDrvStateMachineTimeout(int axis_no, double seconds);*/
    nvals = sscanf(myarg_1,
                   "SetAxisDrvStateMachineTimeout(%d,%lf)",
                   &iValue,
                   &dValue);

    if (nvals == 2) {
      return setAxisDrvStateMachineTimeout(iValue, dValue);
    }

    /*int Cfg.SetAxisDrvReduceTorqueEnable(int axis_no, int enable);*/
    nvals = sscanf(myarg_1,
                   "SetAxisDrvReduceTorqueEnable(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisDrvReduceTorqueEnable(iValue, iValue2);
    }

    /*int Cfg.SetAxisDrvType(int axis_no, int type);*/
    nvals = sscanf(myarg_1, "SetAxisDrvType(%d,%d)", &iValue, &iValue2);

    if (nvals == 2) {
      LOGERR(
        "%s/%s:%d: Command obsolete. Use Cfg.CreateAxis(<id>,<type>,<drvType>) instead  (0x%x).\n",
        __FILE__,
        __FUNCTION__,
        __LINE__,
        ERROR_MAIN_OBSOLETE_COMMAND);

      // return setAxisDrvType(iValue, iValue2);
    }

    if (cfgFastSetAxisDrv) {
      return 0;
    }
  }

  /*int Cfg.SetAxisAutoModeCmdHoming(int axis_no, int cmd);*/
  nvals =
    sscanf(myarg_1, "SetAxisAutoModeCmdHoming(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisAutoModeCmdHoming(iValue, iValue2);
  }

  /*int Cfg.SetAxisAutoModeCmdMotion(int axis_no, int cmd);*/
  nvals =
    sscanf(myarg_1, "SetAxisAutoModeCmdMotion(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisAutoModeCmdMotion(iValue, iValue2);
  }

  /*int Cfg.SetAxisModRange(int axis_no, double range);*/
  nvals = sscanf(myarg_1, "SetAxisModRange(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisModRange(iValue, dValue);
  }

  /*int Cfg.SetAxisModType(int axis_no, int type);*/
  nvals = sscanf(myarg_1, "SetAxisModType(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisModType(iValue, iValue2);
  }

  /*int Cfg.SetAxisAutoResetError(int axis_no, int autoResetError);*/
  nvals = sscanf(myarg_1, "SetAxisAutoResetError(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisAutoResetError(iValue, iValue2);
  }

  /*int Cfg.SetAxisDisableAtErrorReset(int axis_no, int disable);*/
  nvals = sscanf(myarg_1,
                 "SetAxisDisableAtErrorReset(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisDisableAtErrorReset(iValue, iValue2);
  }

  /*int Cfg.SetAxisAllowSourceChangeWhenEnabled(int axis_no, int allow);*/
  nvals = sscanf(myarg_1,
                 "SetAxisAllowSourceChangeWhenEnabled(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisAllowSourceChangeWhenEnabled(iValue, iValue2);
  }

  /*int Cfg.SetAxisSrcChgEn(int axis_no, int allow);*/
  nvals = sscanf(myarg_1,
                 "SetAxisSrcChgEn(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisAllowSourceChangeWhenEnabled(iValue, iValue2);
  }

  /*int Cfg.SetDiagAxisIndex(int axis_no);*/
  nvals = sscanf(myarg_1, "SetDiagAxisIndex(%d)", &iValue);

  if (nvals == 1) {
    return setDiagAxisIndex(iValue);
  }

  /*int Cfg.SetDiagAxisFreq(int nFreq);*/
  nvals = sscanf(myarg_1, "SetDiagAxisFreq(%d)", &iValue);

  if (nvals == 1) {
    return setDiagAxisFreq(iValue);
  }

  /*int Cfg.SetDiagAxisEnable(int nDiag);*/
  nvals = sscanf(myarg_1, "SetDiagAxisEnable(%d)", &iValue);

  if (nvals == 1) {
    return setDiagAxisEnable(iValue);
  }

  /*int Cfg.SetAxisHomePosition(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisHomePosition(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisHomePos(iValue, dValue);
  }

  /*int Cfg.SetAxisHomeVelTowardsCam(int axis_no, double value);*/
  nvals =
    sscanf(myarg_1, "SetAxisHomeVelTowardsCam(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisHomeVelTowardsCam(iValue, dValue);
  }

  /*int Cfg.SetAxisHomeVelOffCam(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisHomeVelOffCam(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisHomeVelOffCam(iValue, dValue);
  }

  if (!strncmp(myarg_1, "SetAxisEnc", 10)) {
    /*int Cfg.SetAxisEncAllowOverUnderFlow(int axis_no, int allow);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncAllowOverUnderFlow(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return  setAxisEncAllowOverUnderFlow(iValue, iValue2);
    }
  }

  /*int Cfg.SetAxisHomeLatchCountOffset(int axis_no, int count);*/
  nvals = sscanf(myarg_1,
                 "SetAxisHomeLatchCountOffset(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    printf("WARNING: The command Cfg.SetAxisHomeLatchCountOffset() will be obsolete in newer versions."
           "Please use Cfg.SetAxisEncHomeLatchCountOffset() instead.\n");
    return setAxisEncHomeLatchCountOffset(iValue, iValue2);
  }

  // new better name.. still support old name.

  if (!strncmp(myarg_1, "SetAxisEnc", 10)) {
    /*int Cfg.SetAxisEncHomeLatchCountOffset(int axis_no, int count);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncHomeLatchCountOffset(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisEncHomeLatchCountOffset(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncHomeLatchArmControlWord(int axis_no, uint64 control, int bitCount);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncHomeLatchArmControlWord(%d,%" PRIu64 ",%d)",
                   &iValue,
                   &u64Value,
                   &iValue2);
    if (nvals == 3) {
      return setAxisEncHomeLatchArmControlWord(iValue,u64Value,iValue2);
    }

    /*int Cfg.SetAxisEncTouchProbeArmControlWord(int axis_no, uint64 control, int bitCount);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncTouchProbeArmControlWord(%d,%" PRIu64 ",%d)",
                   &iValue,
                   &u64Value,
                   &iValue2);
    if (nvals == 3) {
      return setAxisEncTouchProbeArmControlWord(iValue,u64Value,iValue2);
    }

    /* Per-encoder relay power configuration (selected configuration encoder). */
    nvals = sscanf(myarg_1, "SetAxisEncMode(%d,%d)", &iValue, &iValue2);
    if (nvals == 2) return setAxisEncMode(iValue, iValue2);
    nvals = sscanf(myarg_1, "SetAxisEncPwrCtrl(%d,%d)", &iValue, &iValue2);
    if (nvals == 2) return setAxisEncPwrCtrl(iValue, iValue2);
    nvals = sscanf(myarg_1, "SetAxisEncPwrBackup(%d,%d,%lf)", &iValue, &iValue2, &dValue);
    if (nvals == 3) return setAxisEncPwrBackup(iValue, iValue2, dValue);
    nvals = sscanf(myarg_1, "SetAxisEncPwrEnable(%d,%d)", &iValue, &iValue2);
    if (nvals == 2) return setAxisEncPwrEnable(iValue, iValue2);
    nvals = sscanf(myarg_1, "SetAxisEncPwrOffDelay(%d,%lf)", &iValue, &dValue);
    if (nvals == 2) return setAxisEncPwrOffDelay(iValue, dValue);
    nvals = sscanf(myarg_1, "SetAxisEncPwrPol(%d,%d)", &iValue, &iValue2);
    if (nvals == 2) return setAxisEncPwrPol(iValue, iValue2);
    nvals = sscanf(myarg_1, "SetAxisEncPwrDelay(%d,%lf)", &iValue, &dValue);
    if (nvals == 2) return setAxisEncPwrDelay(iValue, dValue);
    nvals = sscanf(myarg_1, "SetAxisEncPwrTimeout(%d,%lf)", &iValue, &dValue);
    if (nvals == 2) return setAxisEncPwrTimeout(iValue, dValue);

    nvals = sscanf(myarg_1,
                   "SetAxisEncInvHwReady(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisEncInvHwReady(iValue, iValue2);
    }
  }

  /*int Cfg.SetAxisErrorId(int axis_no, int errorid);*/
  nvals = sscanf(myarg_1,
                 "SetAxisErrorId(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisErrorId(iValue, iValue2);
  }

  /*int Cfg.SetEnableFuncCallDiag(int nEnable);*/
  nvals = sscanf(myarg_1, "SetEnableFuncCallDiag(%d)", &iValue);

  if (nvals == 1) {
    return setEnableFunctionCallDiag(iValue);
  }

  /*int Cfg.SetTraceMask(int mask);*/
  nvals = sscanf(myarg_1, "SetTraceMask(%d)", &iValue);

  if (nvals == 1) {
    debug_print_flags = iValue;
    return 0;
  }

  /*int Cfg.SetTraceMaskBit(int bitToSet, int value);*/
  nvals = sscanf(myarg_1, "SetTraceMaskBit(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    WRITE_DIAG_BIT(iValue, iValue2);
    return 0;
  }

  /*int Cfg.SetEnableTimeDiag(int nEnable);*/
  nvals = sscanf(myarg_1, "SetEnableTimeDiag(%d)", &iValue);

  if (nvals == 1) {
    return setEnableTimeDiag(iValue);
  }

  /*int Cfg.SetAxisBlockCom(int axis_no, int block);*/
  nvals = sscanf(myarg_1, "SetAxisBlockCom(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisBlockCom(iValue, iValue2);
  }

  /*int Cfg.SetAxisTrajStartPos(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisTrajStartPos(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisTrajStartPos(iValue, dValue);
  }

  /*int Cfg.SetAxisJerk(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisJerk(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisJerk(iValue, dValue);
  }

  /*int Cfg.SetAxisAcc(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisAcc(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisAcceleration(iValue, dValue);
  }

  /*int Cfg.SetAxisDec(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisDec(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisDeceleration(iValue, dValue);
  }

  /*int Cfg.SetAxisVel(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisVel(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisTargetVel(iValue, dValue);
  }

  /*int Cfg.SetAxisTweakDist(int axis_no, double value);*/
  nvals = sscanf(myarg_1, "SetAxisTweakDist(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisTweakDist(iValue, dValue);
  }

  /*int Cfg.SetAxisVelAccDecTime(int axis_no, double vel,double timeToVel);*/

  /* Set Velcoity acceleration and deceleration
   * Acceleration and deceleration is defined by time to reach velocity.
   * (because motor record uses this concept)
  */
  nvals = sscanf(myarg_1,
                 "SetAxisVelAccDecTime(%d,%lf,%lf)",
                 &iValue,
                 &dValue,
                 &dValue2);

  if (nvals == 3) {
    double acc = 0;

    if (dValue2 != 0) {
      acc = fabs(dValue / dValue2);
    }

    // Set velocity
    int errorCode = setAxisTargetVel(iValue, dValue);

    if (errorCode) {
      return errorCode;
    }

    // Set acceleration
    errorCode = setAxisAcceleration(iValue, acc);

    if (errorCode) {
      return errorCode;
    }

    // Set deceleration
    return setAxisDeceleration(iValue, acc);
  }

  /*int Cfg.SetAxisPLCTrajVelFilterEnable(int axis_no, int enable);*/
  nvals = sscanf(myarg_1,
                 "SetAxisPLCTrajVelFilterEnable(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisPLCTrajVelFilterEnable(iValue, iValue2);
  }

  /*int Cfg.SetAxisPLCTrajVelFilterSize(int axis_no, int size);*/
  nvals = sscanf(myarg_1,
                 "SetAxisPLCTrajVelFilterSize(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisPLCTrajVelFilterSize(iValue, iValue2);
  }

  /*int Cfg.SetAxisPLCEncVelFilterEnable(int axis_no, int enable);*/
  nvals = sscanf(myarg_1,
                 "SetAxisPLCEncVelFilterEnable(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisPLCEncVelFilterEnable(iValue, iValue2);
  }

  /*int Cfg.SetAxisPLCEncVelFilterSize(int axis_no, int size);*/
  nvals = sscanf(myarg_1,
                 "SetAxisPLCEncVelFilterSize(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisPLCEncVelFilterSize(iValue, iValue2);
  }

  if (!strncmp(myarg_1, "SetAxisEnc", 10)) {
    /*int Cfg.SetAxisEncVelFilterSize(int axis_no, int size);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncVelFilterSize(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisEncVelFilterSize(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncVelFilterEnable(int axis_no, int size);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncVelFilterEnable(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisEncVelFilterEnable(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncPosFilterSize(int axis_no, int size);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncPosFilterSize(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisEncPosFilterSize(iValue, iValue2);
    }

    /*int Cfg.SetAxisEncPosFilterEnable(int axis_no, int size);*/
    nvals = sscanf(myarg_1,
                   "SetAxisEncPosFilterEnable(%d,%d)",
                   &iValue,
                   &iValue2);

    if (nvals == 2) {
      return setAxisEncPosFilterEnable(iValue, iValue2);
    }

    if (cfgFastSetAxisEnc) {
      return 0;
    }
  }

  /*int Cfg.AppendAxisPLCExpr(int axis_no,char *cExpr); */
  nvals = sscanf(myarg_1,
                 "AppendAxisPLCExpr(%d)=%[^\n]",
                 &iValue,
                 cExprBuffer);

  if (nvals == 1) {
    cExprBuffer[0] = '\0';
  }

  if (nvals >= 1) {  // allow empty expression
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AppendAxisPLCExpr");
    // Change all # to ; (since ; is used as command delimiter
    // in tcpip communication)
    size_t str_len = strlen(cExprBuffer);

    int i = 0;

    for (i = 0; i < str_len; i++) {
      if (cExprBuffer[i] == TRANSFORM_EXPR_LINE_END_CHAR) {
        cExprBuffer[i] = ';';
      }
    }
    return appendAxisPLCExpr(iValue, cExprBuffer);
  }

  // nvals = sscanf(myarg_1, "SetPLCExpr(%d,\"%[^\"])",&iValue,cExprBuffer);
  nvals = sscanf(myarg_1, "SetPLCExpr(%d)=%[^\n]", &iValue, cExprBuffer);

  if (nvals == 1) {
    cExprBuffer[0] = '\0';
  }

  if (nvals >= 1) {  // allow empty expression
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("SetPLCExpr");
    // Change all # to ; (since ; is used as command
    // delimiter in tcpip communication)
    size_t str_len = strlen(cExprBuffer);

    int i = 0;

    for (i = 0; i < str_len; i++) {
      if (cExprBuffer[i] == TRANSFORM_EXPR_LINE_END_CHAR) {
        cExprBuffer[i] = ';';
      }
    }
    return setPLCExpr(iValue, cExprBuffer);
  }

  /*int Cfg.AppendPLCExpr(int index,char *cExpr); */
  nvals = sscanf(myarg_1, "AppendPLCExpr(%d)=%[^\n]", &iValue, cExprBuffer);

  if (nvals == 1) {
    cExprBuffer[0] = '\0';
  }

  if (nvals >= 1) {  // allow empty expression
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AppendPLCExpr");
    // Change all # to ; (since ; is used as command
    // delimiter in tcpip communication)
    size_t str_len = strlen(cExprBuffer);

    int i = 0;

    for (i = 0; i < str_len; i++) {
      if (cExprBuffer[i] == TRANSFORM_EXPR_LINE_END_CHAR) {
        cExprBuffer[i] = ';';
      }
    }
    return appendPLCExpr(iValue, cExprBuffer);
  }

  /*int Cfg.AppendAxisPLCExpr(int index,char *cExpr); */
  nvals =
    sscanf(myarg_1, "AppendAxisPLCExpr(%d)=%[^\n]", &iValue, cExprBuffer);

  if (nvals == 1) {
    cExprBuffer[0] = '\0';
  }

  if (nvals >= 1) {  // allow empty expression
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AppendAxisPLCExpr");
    // Change all # to ; (since ; is used as command
    // delimiter in tcpip communication)
    size_t str_len = strlen(cExprBuffer);

    int i = 0;

    for (i = 0; i < str_len; i++) {
      if (cExprBuffer[i] == TRANSFORM_EXPR_LINE_END_CHAR) {
        cExprBuffer[i] = ';';
      }
    }

    // Axis plcs is indexed "above" normal PLCs in the PLC array
    return appendPLCExpr(iValue + ECMC_MAX_PLCS, cExprBuffer);
  }

  /*int Cfg.LoadAxisPLCFile(int index,char *cExpr); */
  nvals = sscanf(myarg_1, "LoadAxisPLCFile(%d,%[^)])", &iValue, cExprBuffer);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadAxisPLCFile");
    // Axis plcs is indexed "above" normal PLCs in the PLC array
    return loadPLCFile(iValue + ECMC_MAX_PLCS, cExprBuffer);
  }

  /*int Cfg.LoadPLCFile(int index,char *cExpr); */
  nvals = sscanf(myarg_1, "LoadPLCFile(%d,%[^)])", &iValue, cExprBuffer);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadPLCFile");
    return loadPLCFile(iValue, cExprBuffer);
  }

  /*int Cfg.LoadPLCLibFile(int index,char *cExpr); */
  nvals = sscanf(myarg_1, "LoadPLCLibFile(%d,%[^)])", &iValue, cExprBuffer);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadPLCLibFile");
    return loadPLCLibFile(iValue, cExprBuffer);
  }

  /*int Cfg.ClearPLCExpr(int plcIndex);*/
  nvals = sscanf(myarg_1, "ClearPLCExpr(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("ClearPLCExpr");
    return clearPLCExpr(iValue);
  }

  /*int Cfg.CompilePLC(int plcIndex);*/
  nvals = sscanf(myarg_1, "CompilePLC(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CompilePLC");
    return compilePLCExpr(iValue);
  }

  /*int Cfg.CompileAxisPLC(int plcIndex);*/
  nvals = sscanf(myarg_1, "CompileAxisPLC(%d)", &iValue);

  if (nvals == 1) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CompileAxisPLC");
    return compileAxisPLCExpr(iValue);
  }

  /*int Cfg.SetAxisAllowCommandsFromPLC(int master_axis_no,
    int value);*/
  nvals = sscanf(myarg_1,
                 "SetAxisAllowCommandsFromPLC(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisAllowCommandsFromPLC(iValue, iValue2);
  }

  /*int Cfg.SetAxisPLCEnable(int master_axis_no, int value);*/
  nvals = sscanf(myarg_1,
                 "SetAxisPLCEnable(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setAxisPLCEnable(iValue, iValue2);
  }

  /*int Cfg.LoadPlugin(int pluginId, char *cFilename, char *configString); */
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "LoadPlugin(%d,%[^,],%[^)])",
                 &iValue,
                 cIdBuffer,
                 cIdBuffer2);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadPlugin");
    return loadPlugin(iValue, cIdBuffer, cIdBuffer2);
  }

  /*int Cfg.LoadCppLogic(int logicId, char *cFilename, char *configString); */
  cIdBuffer[0]  = '\0';
  cIdBuffer2[0] = '\0';
  nvals = sscanf(myarg_1,
                 "LoadCppLogic(%d,%[^,],%[^)])",
                 &iValue,
                 cIdBuffer,
                 cIdBuffer2);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadCppLogic");
    int iRet = loadCppLogic(iValue, cIdBuffer, cIdBuffer2);
    if (iRet) {
      const char* detail = getLastCppLogicErrorMessage();
      if (detail && detail[0]) {
        LOGERR("%s/%s:%d: ERROR: Cfg.LoadCppLogic failed: %s (0x%x).\n",
               __FILE__,
               __FUNCTION__,
               __LINE__,
               detail,
               iRet);
      }
      return iRet;
    }
    return 0;
  }

  /*int Cfg.LoadSafetyPlugin(char *cFilename, char *configString); */
  nvals = sscanf(myarg_1,
                 "LoadSafetyPlugin(%[^,],%[^)])",
                 cIdBuffer,
                 cIdBuffer2);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadSafetyPlugin");
    return loadSafetyPlugin(cIdBuffer, cIdBuffer2);
  }

  /*int Cfg.LoadPlugin(int pluginId, char *cFilename); */
  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1, "LoadPlugin(%d,%[^)])", &iValue, cIdBuffer);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadPlugin");
    return loadPlugin(iValue, cIdBuffer, "");
  }

  /*int Cfg.LoadCppLogic(int logicId, char *cFilename); */
  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1, "LoadCppLogic(%d,%[^)])", &iValue, cIdBuffer);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadCppLogic");
    int iRet = loadCppLogic(iValue, cIdBuffer, "");
    if (iRet) {
      const char* detail = getLastCppLogicErrorMessage();
      if (detail && detail[0]) {
        LOGERR("%s/%s:%d: ERROR: Cfg.LoadCppLogic failed: %s (0x%x).\n",
               __FILE__,
               __FUNCTION__,
               __LINE__,
               detail,
               iRet);
      }
      return iRet;
    }
    return 0;
  }

  /*int Cfg.ReportPlugin(int pluginId); */
  nvals = sscanf(myarg_1, "ReportPlugin(%d)", &iValue);

  if (nvals == 1) {
    return reportPlugin(iValue);
  }

  /*int Cfg.ReportCppLogic(int logicId); */
  nvals = sscanf(myarg_1, "ReportCppLogic(%d)", &iValue);

  if (nvals == 1) {
    return reportCppLogic(iValue);
  }

  /*int Cfg.AppendCppLogicMacros(int logicId)=char *macrosText; */
  cExprBuffer[0] = '\0';
  nvals = sscanf(myarg_1, "AppendCppLogicMacros(%d)=%[^\n]", &iValue, cExprBuffer);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("AppendCppLogicMacros");
    return appendCppLogicMacros(iValue, cExprBuffer);
  }

  /*int Cfg.SetAxisSeqTimeout(int axis_no, int value);  IN seconds!!*/
  nvals = sscanf(myarg_1, "SetAxisSeqTimeout(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisSeqTimeout(iValue, iValue2);
  }

  /*int Cfg.SetAxisHomeAcc(int axis_no, int value); */
  nvals = sscanf(myarg_1, "SetAxisHomeAcc(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisHomeAcc(iValue, dValue);
  }

  /*int Cfg.SetAxisHomeDec(int axis_no, int value); */
  nvals = sscanf(myarg_1, "SetAxisHomeDec(%d,%lf)", &iValue, &dValue);

  if (nvals == 2) {
    return setAxisHomeDec(iValue, dValue);
  }

  /*int Cfg.SetAxisHomeSeqId(int axis_no, int value); */
  nvals = sscanf(myarg_1, "SetAxisHomeSeqId(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisHomeSeqId(iValue, iValue2);
  }

  /*int Cfg.SetAxisHomePostMoveEnable(int axis_no, int value); */
  nvals =
    sscanf(myarg_1, "SetAxisHomePostMoveEnable(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setAxisHomePostMoveEnable(iValue, iValue2);
  }

  /*int Cfg.SetAxisHomePostMoveTargetPosition(int axis_no, int value); */
  nvals = sscanf(myarg_1,
                 "SetAxisHomePostMoveTargetPosition(%d,%lf)",
                 &iValue,
                 &dValue);

  if (nvals == 2) {
    return setAxisHomePostMoveTargetPosition(iValue, dValue);
  }

  /*int Cfg.SetAxisHomePostMvPos(int axis_no, int value); */
  nvals = sscanf(myarg_1,
                 "SetAxisHomePostMvPos(%d,%lf)",
                 &iValue,
                 &dValue);

  if (nvals == 2) {
    return setAxisHomePostMoveTargetPosition(iValue, dValue);
  }

  /*int Cfg.CreateStorage(int index, int elements, int bufferType);*/
  nvals = sscanf(myarg_1,
                 "CreateStorage(%d,%d,%d)",
                 &iValue,
                 &iValue2,
                 &iValue3);

  if (nvals == 3) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("CreateStorage");
    return createDataStorage(iValue, iValue2, iValue3);
  }

  /*int Cfg.SetStorageEnablePrintouts(int indexStorage,int enable);*/
  nvals =
    sscanf(myarg_1, "SetStorageEnablePrintouts(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    return setStorageEnablePrintouts(iValue, iValue2);
  }

  /*int Cfg.PrintDataStorage(int indexStorage);*/
  nvals = sscanf(myarg_1, "PrintDataStorage(%d)", &iValue);

  if (nvals == 1) {
    return printStorageBuffer(iValue);
  }

  /*int Cfg.SetDataStorageCurrentDataIndex(0,10)"*/
  nvals = sscanf(myarg_1,
                 "SetDataStorageCurrentDataIndex(%d,%d)",
                 &iValue,
                 &iValue2);

  if (nvals == 2) {
    return setDataStorageCurrentDataIndex(iValue, iValue2);
  }

  /*int Cfg.ClearStorage(int indexStorage);*/
  nvals = sscanf(myarg_1, "ClearStorage(%d)", &iValue);

  if (nvals == 1) {
    return clearStorage(iValue);
  }

  cExprBuffer[0] = '\0';
  /*int Cfg.LoadLUTFile(int index,char *cExpr); */
  nvals = sscanf(myarg_1, "LoadLUTFile(%d,%[^)])", &iValue, cExprBuffer);

  if (nvals == 2) {
    RETURN_ERROR_IF_RUNTIME_CFG_CMD("LoadLUTFile");
    return loadLUT(iValue, cExprBuffer);
  }

  /*int Cfg.IocshCmd=<command string>*/
  nvals = sscanf(myarg_1, "IocshCmd=%[^\n]", cExprBuffer);

  if (nvals == 1) {
    return iocshCmd(cExprBuffer);
  }

  return ERROR_MAIN_PARSER_UNKOWN_CMD;
}

static int handleTwincatSyntax(const char           *myarg_1,
                               ecmcOutputBufferType *buffer) {
  int motor_axis_no = 0;
  int iValue        = 0;
  double fValue     = 0;

  /* From here on, only M1. commands */
  /* e.g. M1.nCommand=3 */
  int nvals = sscanf(myarg_1, "M%d.", &motor_axis_no);

  if (nvals != 1) {
    SEND_OK_OR_ERROR_AND_RETURN(ERROR_MAIN_PARSER_UNKOWN_CMD);
  }
  AXIS_CHECK_RETURN_USED_BUFFER(motor_axis_no);
  myarg_1 = strchr(myarg_1, '.');

  if (!myarg_1) {
    SEND_OK_OR_ERROR_AND_RETURN(ERROR_MAIN_PARSER_UNKOWN_CMD);
  }
  myarg_1++;  /* Jump over '.' */

  /* sErrorMessage?  */
  if (!strcmp(myarg_1, "sErrorMessage?")) {
    cmd_buf_printf(buffer, "%s",
                   getErrorString(getAxisErrorID(motor_axis_no)));
    return 0;
  }

  /* nCommand=3 */
  nvals = sscanf(myarg_1, "nCommand=%d", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisCommand(motor_axis_no, iValue));
  }

  /* nCmdData=1 */
  nvals = sscanf(myarg_1, "nCmdData=%d", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisCmdData(motor_axis_no, iValue));
  }

  /* bEnable= */
  nvals = sscanf(myarg_1, "bEnable=%d", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisEnable(motor_axis_no, iValue));
  }

  /* bExecute= */
  nvals = sscanf(myarg_1, "bExecute=%d", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisExecute(motor_axis_no, iValue));
  }

  /* bReset= */
  nvals = sscanf(myarg_1, "bReset=%d", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(axisErrorReset(motor_axis_no, iValue));
  }

  /* fPosition=100 */
  nvals = sscanf(myarg_1, "fPosition=%lf", &fValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisTargetPos(motor_axis_no, fValue));
  }

  /* fVelocity=20 */
  nvals = sscanf(myarg_1, "fVelocity=%lf", &fValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisTargetVel(motor_axis_no, fValue));
  }

  /* fAcceleration=1000 */
  nvals = sscanf(myarg_1, "fAcceleration=%lf", &fValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisAcceleration(motor_axis_no, fValue));
  }

  /* fDeceleration=1000 */
  nvals = sscanf(myarg_1, "fDeceleration=%lf", &fValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisDeceleration(motor_axis_no, fValue));
  }

  /* fHomePosition=100 */
  nvals = sscanf(myarg_1, "fHomePosition=%lf", &fValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(setAxisHomePos(motor_axis_no, fValue));
  }

  if (0 == strcmp(myarg_1, "stAxisStatus?")) {
    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisEnabled(motor_axis_no, &iValue));
    int bEnable = iValue;

    int bReset = 0;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisExecute(motor_axis_no, &iValue));
    int bExecute = iValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisCommand(motor_axis_no, &iValue));
    unsigned nCommand = iValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisCmdData(motor_axis_no, &iValue));
    unsigned nCmdData = iValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisTargetVel(motor_axis_no, &fValue));
    double fVelocity = fValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisTargetPos(motor_axis_no, &fValue));
    double fPosition = fValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisAcceleration(motor_axis_no,
                                                       &fValue));
    double fAcceleration = fValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisDeceleration(motor_axis_no,
                                                       &fValue));
    double fDecceleration = fValue;

    int bJogFwd = 0;
    int bJogBwd = 0;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisAtHardFwd(motor_axis_no, &iValue));
    int bLimitFwd = iValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisAtHardBwd(motor_axis_no, &iValue));
    int bLimitBwd = iValue;


    double fOverride = 100;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisAtHome(motor_axis_no, &iValue));
    int bHomeSensor = iValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisEnabled(motor_axis_no, &iValue));
    int bEnabled = iValue;

    int bError        = getAxisError(motor_axis_no);
    unsigned nErrorId = getAxisErrorID(motor_axis_no);

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisEncVelAct(motor_axis_no, &fValue));
    double fActVelocity = fValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisEncPosAct(motor_axis_no, &fValue));
    double fActPostion = fValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisCntrlError(motor_axis_no, &fValue));
    double fActDiff = fValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisEncHomed(motor_axis_no, &iValue));
    int bHomed = iValue;

    IF_ERROR_SEND_ERROR_AND_RETURN(getAxisBusy(motor_axis_no, &iValue));
    int bBusy = iValue;

    //    cmd_buf_printf("Main.M%d.stAxisStatus="
    //                   "%d,%d,%d,%u,%u,%g,%g,%g,%g,%d,"
    //                   "%d,%d,%d,%g,%d,%d,%d,%u,%g,%g,%g,%d,%d",
    //                   motor_axis_no,
    //                   bEnable,        /*  1 */
    //                   bReset,         /*  2 */
    //                   bExecute,       /*  3 */
    //                   nCommand,       /*  4 */
    //                   nCmdData,       /*  5 */
    //                   fVelocity,      /*  6 */
    //                   fPosition,      /*  7 */
    //                   fAcceleration,  /*  8 */
    //                   fDecceleration, /*  9 */
    //                   bJogFwd,        /* 10 */
    //                   bJogBwd,        /* 11 */
    //                   bLimitFwd,      /* 12 */
    //                   bLimitBwd,      /* 13 */
    //                   fOverride,      /* 14 */
    //                   bHomeSensor,    /* 15 */
    //                   bEnabled,       /* 16 */
    //                   bError,         /* 17 */
    //                   nErrorId,       /* 18 */
    //                   fActVelocity,   /* 19 */
    //                   fActPostion,    /* 20 */
    //                   fActDiff,       /* 21 */
    //                   bHomed,         /* 22 */
    //                   bBusy           /* 23 */
    //                   );
    cmd_buf_printf(buffer, "Main.M%d.stAxisStatus="
                           "%d,%d,%d,%u,%u,%g,%g,%g,%g,%d,"
                           "%d,%d,%d,%g,%d,%d,%d,%u,%g,%g,%g,%d,%d",
                   motor_axis_no, /*  0 */
                   bEnable, /*  1 */
                   bReset, /*  2 */
                   bExecute, /*  3 */
                   nCommand, /*  4 */
                   nCmdData, /*  5 */
                   fVelocity, /*  6 */
                   fPosition, /*  7 */
                   fAcceleration, /*  8 */
                   fDecceleration, /*  9 */
                   bJogFwd, /* 10 */
                   bJogBwd, /* 11 */
                   bLimitFwd, /* 12 */
                   bLimitBwd, /* 13 */
                   fOverride, /* 14 */
                   bHomeSensor, /* 15 */
                   bEnabled, /* 16 */
                   bError, /* 17 */
                   nErrorId, /* 18 */
                   fActVelocity, /* 19 */
                   fActPostion, /* 20 */
                   fActDiff, /* 21 */
                   bHomed, /* 22 */
                   bBusy); /* 23 */
    return 0;
  }

  if (0 == strcmp(myarg_1, "bBusy?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisBusy(motor_axis_no, &iValue));
  }

  /* bError?  */
  if (!strcmp(myarg_1, "bError?")) {
    iValue = getAxisError(motor_axis_no);
    cmd_buf_printf(buffer, "%d", iValue);
    return 0;
  }

  /* nErrorId? */
  if (!strcmp(myarg_1, "nErrorId?")) {
    iValue = getAxisErrorID(motor_axis_no);
    cmd_buf_printf(buffer, "%d", iValue);
    return 0;
  }

  /* bEnable? */
  if (!strcmp(myarg_1, "bEnable?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnable(motor_axis_no, &iValue));
  }

  /* bEnabled? */
  if (!strcmp(myarg_1, "bEnabled?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnabled(motor_axis_no,
                                                       &iValue));
  }

  /* bExecute? */
  if (!strcmp(myarg_1, "bExecute?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisExecute(motor_axis_no,
                                                       &iValue));
  }

  /* bReset? */
  if (!strcmp(myarg_1, "bReset?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisReset(motor_axis_no, &iValue));
  }

  /* bHomeSensor? */
  if (0 == strcmp(myarg_1, "bHomeSensor?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAtHome(motor_axis_no, &iValue));
  }

  /* bLimitBwd? */
  if (0 == strcmp(myarg_1, "bLimitBwd?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAtHardBwd(motor_axis_no,
                                                         &iValue));
  }

  /* bLimitFwd? */
  if (0 == strcmp(myarg_1, "bLimitFwd?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAtHardFwd(motor_axis_no,
                                                         &iValue));
  }

  /* bHomed? */
  if (0 == strcmp(myarg_1, "bHomed?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncHomed(motor_axis_no,
                                                        &iValue));
  }

  /* bDone? */
  if (0 == strcmp(myarg_1, "bDone?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDone(motor_axis_no,
                                                    &iValue));
  }

  /* fActPosition? */
  if (0 == strcmp(myarg_1, "fActPosition?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncPosAct(motor_axis_no,
                                                            &fValue));
  }

  /* fActVelocity? */
  if (0 == strcmp(myarg_1, "fActVelocity?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncVelAct(motor_axis_no,
                                                            &fValue));
  }

  /* fVelocity? */
  if (0 == strcmp(myarg_1, "fVelocity?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisTargetVel(motor_axis_no,
                                                            &fValue));
  }

  /* fPosition? */
  if (0 == strcmp(myarg_1, "fPosition?")) {
    /* The "set" value */
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisTargetPos(motor_axis_no,
                                                            &fValue));
  }

  /* nCommand? */
  if (0 == strcmp(myarg_1, "nCommand?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisCommand(motor_axis_no,
                                                       &iValue));
  }

  /* nCmdData? */
  if (0 == strcmp(myarg_1, "nCmdData?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisCmdData(motor_axis_no,
                                                       &iValue));
  }

  /*nMotionAxisID? */
  if (0 == strcmp(myarg_1, "nMotionAxisID?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisID(motor_axis_no, &iValue));
  }

  /*fAcceleration? */
  if (0 == strcmp(myarg_1, "fAcceleration?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisAcceleration(motor_axis_no,
                                                               &fValue));
  }

  /*fDeceleration? */
  if (0 == strcmp(myarg_1, "fDeceleration?")) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisDeceleration(motor_axis_no,
                                                               &fValue));
  }

  return 0;
}

static int motorHandleOneArgWithOrigin(const char *myarg_1,
                                      ecmcOutputBufferType *buffer,
                                      int fromNetwork) {
  const char *rawCmd = myarg_1;
  int iValue        = 0;
  int iValue2       = 0;
  int iValue3       = 0;
  int iValue4       = 0;
  int iValue5       = 0;
  uint32_t u32Value = 0;
  uint64_t u64Value = 0;
  uint64_t i64Value = 0;
  double   fValue   = 0;
  int motor_axis_no = 0;
  int nvals         = 0;
  double dValue1, dValue2, dValue3, dValue4;
  int fastGetAxisAny   = 0;
  int fastGetAxisCntrl = 0;
  int fastGetAxisMon   = 0;
  int fastGetAxisDrv   = 0;
  int fastGetAxisEnc   = 0;

  //if (buffer->buffer == NULL) {
  //  return ERROR_MAIN_PARSER_BUFFER_NULL;
  //}
  int errorCode = 0;
  if (!ecmcInitDone) {
    errorCode = ecmcInitThread();
    if(errorCode) {
      return errorCode;
    }
    ecmcInitDone = 1;
  }

  // Check Command length
  if (strlen(myarg_1) >= ECMC_CMD_MAX_SINGLE_CMD_LENGTH - 1) {
    LOGERR("%s/%s:%d: Command too long. Command buffer size %d :(0x%x).\n",
           __FILE__,
           __FUNCTION__,
           __LINE__,
           ECMC_CMD_MAX_SINGLE_CMD_LENGTH,
           ERROR_MAIN_PARSER_CMD_TO_LONG);
    return ERROR_MAIN_PARSER_CMD_TO_LONG;
  }

  if ((appModeStat == ECMC_MODE_RUNTIME) &&
      (strncmp(rawCmd, "Cfg.", 4) == 0)) {
    printf("ecmcCmdParser: %s\n", rawCmd);
    fflush(stdout);
  }

  /* Main.*/
  if (!strncmp(myarg_1, Main_dot_str, strlen(Main_dot_str))) {
    myarg_1 += strlen(Main_dot_str);
    return handleTwincatSyntax(myarg_1, buffer);
  }

  /* ADSPORT= */
  if (!strncmp(myarg_1, ADSPORT_equals_str, strlen(ADSPORT_equals_str))) {
    int err_code;
    int nvals;
    unsigned int adsport;
    const char  *myarg_tmp;
    char dot_tmp = 0;

    myarg_1 += strlen(ADSPORT_equals_str);
    nvals    = sscanf(myarg_1, "%u/.ADR%c", &adsport, &dot_tmp);

    if ((nvals == 2) && (dot_tmp == '.')) {
      /* .ADR commands are handled here */
      err_code = motorHandleADS_ADR(myarg_1, buffer);

      if (err_code == -1)return 0;

      SEND_OK_OR_ERROR_AND_RETURN(err_code);
      return 0;
    }
    nvals = sscanf(myarg_1, "%u/", &adsport);

    if (nvals != 1) {
      return 0;
    }
    myarg_tmp = strchr(myarg_1, '/');

    if (!myarg_tmp) {
      return 0;
    }

    /* Jump over digits and '/' */
    myarg_1 = myarg_tmp + 1;
  }

  // Check if configuration command
  if (0 == strncmp(myarg_1, Cfg_dot_str, strlen(Cfg_dot_str))) {
    myarg_1 += strlen(Cfg_dot_str);
    SEND_OK_OR_ERROR_AND_RETURN(handleCfgCommand(myarg_1, fromNetwork));
  }

  fastGetAxisAny   = !strncmp(myarg_1, "GetAxis", 7);
  fastGetAxisCntrl = !strncmp(myarg_1, "GetAxisCntrl", 12);
  fastGetAxisMon   = !strncmp(myarg_1, "GetAxisMon", 10);
  fastGetAxisDrv   = !strncmp(myarg_1, "GetAxisDrv", 10);
  fastGetAxisEnc   = !strncmp(myarg_1, "GetAxisEnc", 10);

  /* GetBlockCfgCmdsInRuntime() */
  if (!strcmp(myarg_1, "GetBlockCfgCmdsInRuntime()")) {
    cmd_buf_printf(buffer, "%d", blockCmdParserInRt);
    return 0;
  }

  // Fast path: jump directly to GetAxis parser region.
  if (fastGetAxisAny) {
    goto parse_get_axis_commands;
  }

  /* .THIS.sFeatures? */
  if (0 == strcmp(myarg_1, sFeaturesQ_str)) {
    cmd_buf_printf(buffer, "%s", "ecmc;stv2");
    return 0;
  }

  /* GetControllerError()*/
  if (!strcmp(myarg_1, "GetControllerError()")) {
    cmd_buf_printf(buffer, "%d", getControllerError());
    return 0;
  }

  /* ControllerErrorReset()*/
  if (!strcmp(myarg_1, "ControllerErrorReset()")) {
    SEND_OK_OR_ERROR_AND_RETURN(controllerErrorReset());
  }

  /* GetControllerErrorMessage() */
  if (!strcmp(myarg_1, "GetControllerErrorMessage()")) {
    cmd_buf_printf(buffer, "%s", getErrorString(getControllerError()));
    return 0;
  }

  /*ReadEcEntry(int nSlave, int nEntry)*/
  nvals = sscanf(myarg_1, "ReadEcEntry(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT64(readEcEntry(iValue, iValue2,
                                                      &i64Value));
  }

  /*ReadEcEntryIDString(int nSlavePosition,char *cEntryID*/
  nvals = sscanf(myarg_1, "ReadEcEntryIDString(%d,%[^)])", &iValue, cIdBuffer);

  if (nvals == 2) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT64(readEcEntryIDString(iValue,
                                                              cIdBuffer,
                                                              &i64Value));
  }

  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1, "ReadEcEntryIDString(%[^)])", cIdBuffer);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT64(readEcEntryIDString(-1,
                                                              cIdBuffer,
                                                              &i64Value));
  }

  /*ReadEcEntryIndexIDString(int nSlavePosition,char *cEntryID)*/
  nvals = sscanf(myarg_1,
                 "ReadEcEntryIndexIDString(%d,%[^)])",
                 &iValue2,
                 cIdBuffer);

  if (nvals == 2) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(readEcEntryIndexIDString(iValue2,
                                                                 cIdBuffer,
                                                                 &iValue));
  }

  cIdBuffer[0] = '\0';
  nvals = sscanf(myarg_1, "ReadEcEntryIndexIDString(%[^)])", cIdBuffer);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(readEcEntryIndexIDString(-1,
                                                                 cIdBuffer,
                                                                 &iValue));
  }

  /*ReadEcSlaveIndex(int nSlavePosition,int *nValue)*/
  nvals = sscanf(myarg_1, "ReadEcSlaveIndex(%d)", &iValue2);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(readEcSlaveIndex(iValue2, &iValue));
  }

  /*WriteEcEntry(int nSlave, int nEntry,int iValue)*/
  nvals =
    sscanf(myarg_1, "WriteEcEntry(%d,%d,%d)", &iValue, &iValue2, &iValue3);

  if (nvals == 3) {
    SEND_OK_OR_ERROR_AND_RETURN(writeEcEntry(iValue, iValue2, iValue3));
  }

  if (strncmp(myarg_1, "WritePLCVarOnce(", sizeof("WritePLCVarOnce(")-1) == 0) {
    int end = 0;
    nvals = sscanf(myarg_1, "WritePLCVarOnce(%d,%95[^,],%lf,%d)%n",
                   &iValue, cIdBuffer, &dValue1, &iValue2, &end);
    if (nvals == 4 && end && !myarg_1[end]) {
      SEND_OK_OR_ERROR_AND_RETURN(submitOnlinePlcWrite(iValue, cIdBuffer, dValue1, iValue2));
    }
  }
  if (strncmp(myarg_1, "GetAsynGroup(", sizeof("GetAsynGroup(")-1) == 0) {
    int end = 0;
    nvals = sscanf(myarg_1, "GetAsynGroup(%63[^)])%n", cIdBuffer, &end);
    if (nvals != 1 || !end || myarg_1[end]) return ERROR_MAIN_PARSER_INVALID_FORMAT;
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(ecmcGetAsynGroup(cIdBuffer, &iValue));
  }
  if (strcmp(myarg_1, "GetPLCWriteToken()") == 0) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getOnlinePlcWriteToken(&iValue));
  }
  if (strncmp(myarg_1, "GetPLCWriteStatus(", sizeof("GetPLCWriteStatus(")-1) == 0) {
    int end = 0;
    nvals = sscanf(myarg_1, "GetPLCWriteStatus(%d)%n", &iValue2, &end);
    if (nvals == 1 && end && !myarg_1[end]) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getOnlinePlcWriteStatus(iValue2, &iValue));
    }
  }

  /*WritePLCVar(int plcIndex,const char* varName,double value)*/
  nvals = sscanf(myarg_1,
                 "WritePLCVar(%d,%[^,],%lf)",
                 &iValue,
                 cIdBuffer,
                 &dValue1);

  if (nvals == 3) {
    SEND_OK_OR_ERROR_AND_RETURN(writePLCVar(iValue, cIdBuffer, dValue1));
  }

  /*ReadPLCVar(int plcIndex,const char* varName,double *value)*/
  nvals = sscanf(myarg_1, "ReadPLCVar(%d,%[^)])", &iValue, cIdBuffer);

  if (nvals == 2) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(readPLCVar(iValue, cIdBuffer,
                                                      &fValue));
  }


  /*EcReadSdo(uint16_t slave_position,uint16_t sdo_index,uint8_t sdo_subindex,
  int byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcReadSdo(%d,0x%x,0x%x,%d)",
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 4) {
    SEND_RESULT_OR_ERROR_AND_RETURN_UINT(ecReadSdo(iValue2, iValue3, iValue4,
                                                   iValue5, &u32Value));
  }

  /*EcReadSoE(uint16_t  slavePosition,
              uint8_t   driveNo,
              uint16_t  idn,
              size_t    byteSize)*/
  nvals = sscanf(myarg_1,
                 "EcReadSoE(%d,%d,%d,%d)",
                 &iValue2,
                 &iValue3,
                 &iValue4,
                 &iValue5);

  if (nvals == 4) {
    if (iValue5 <= 0 || (size_t)iValue5 > sizeof(u64Value)) {
      return ERROR_MAIN_PARSER_INVALID_FORMAT;
    }
    SEND_RESULT_OR_ERROR_AND_RETURN_UINT64(ecReadSoE(iValue2, iValue3, iValue4,
                                                     iValue5,
                                                     (uint8_t *)(&u64Value)));
  }

  /*EcGetSlaveVendorId(int nSlavePosition,int *nValue)*/
  nvals = sscanf(myarg_1, "EcGetSlaveVendorId(%d)", &iValue2);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_UINT(ecGetSlaveVendorId(0, iValue2,
                                                            &u32Value));
  }

  /*EcGetSlaveProductCode(int nSlavePosition,int *nValue)*/
  nvals = sscanf(myarg_1, "EcGetSlaveProductCode(%d)", &iValue2);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_UINT(ecGetSlaveProductCode(0, iValue2,
                                                               &u32Value));
  }

  /*EcGetSlaveRevisionNum(int nSlavePosition,int *nValue)*/
  nvals = sscanf(myarg_1, "EcGetSlaveRevisionNum(%d)", &iValue2);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_UINT(ecGetSlaveRevisionNum(0, iValue2,
                                                               &u32Value));
  }

  /*EcGetSlaveSerialNum(int nSlavePosition,int *nValue)*/
  nvals = sscanf(myarg_1, "EcGetSlaveSerialNum(%d)", &iValue2);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_UINT(ecGetSlaveSerialNum(0, iValue2,
                                                             &u32Value));
  }

  /*EcGetSlaveSdoReadSupport(int nSlavePosition,int *nValue)*/
  nvals = sscanf(myarg_1, "EcGetSlaveSdoReadSupport(%d)", &iValue2);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_UINT(ecGetSlaveSdoReadSupport(0, iValue2,
                                                                 &u32Value));
  }

  nvals = sscanf(myarg_1, "EcGetSdoRTObjectIndex(%d,%255[^)])", &iValue2, cIdBuffer);
  if (nvals == 2) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(ecGetSdoRTObjectIndex(iValue2, cIdBuffer, &iValue));
  }

  /*EcGetMemMapId(char *strName)*/
  nvals = sscanf(myarg_1, "EcGetMemMapId(%[^)])", cIdBuffer);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(ecGetMemMapId(cIdBuffer, &iValue));
  }

parse_get_axis_commands:

  if (fastGetAxisCntrl) {
    goto parse_getaxiscntrl;
  }

  if (fastGetAxisMon) {
    goto parse_getaxismon;
  }

  if (fastGetAxisDrv) {
    goto parse_getaxisdrv;
  }

  if (fastGetAxisEnc) {
    goto parse_getaxisenc;
  }

  /*GetAxisGroupIndexByName(char *groupName)*/
  nvals = sscanf(myarg_1, "GetAxisGroupIndexByName(%[^)])", cIdBuffer);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisGroupIndexByName(cIdBuffer, &iValue));
  }

  if (strcmp(myarg_1, "GetMotionSeqCount()") == 0) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getMotionSeqCount(&iValue));
  }

  /*GetAxisGroupIndexByName()*/
  nvals = strcmp(myarg_1, "GetAxisGroupCount()");

  if (nvals == 0) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisGroupCount(&iValue));
  }
  

  /*GetAxisBlockCom(int nAxis)*/
  nvals = sscanf(myarg_1, "GetAxisBlockCom(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisBlockCom(motor_axis_no,
                                                        &iValue));
  }

  /*GetAxisCycleCounter(int nAxis)*/
  nvals = sscanf(myarg_1, "GetAxisCycleCounter(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisCycleCounter(motor_axis_no,
                                                            &iValue));
  }

  /*GetAxisType(int nAxis)*/
  nvals = sscanf(myarg_1, "GetAxisType(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisType(motor_axis_no, &iValue));
  }

parse_getaxiscntrl:
  if (!strncmp(myarg_1, "GetAxisCntrl", 12)) {
    /*GetAxisCntrlKp(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlKp(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlKp(motor_axis_no,
                                                            &fValue));
    }

    /*GetAxisCntrlKi(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlKi(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlKi(motor_axis_no,
                                                            &fValue));
    }

    /*GetAxisCntrlKd(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlKd(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlKd(motor_axis_no,
                                                            &fValue));
    }

    /*GetAxisCntrlKff(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlKff(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlKff(motor_axis_no,
                                                             &fValue));
    }

    /*GetAxisCntrlResetIAtRmp(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlResetIAtRmp(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(
        getAxisCntrlResetIAtRmp(motor_axis_no, &iValue));
    }

    /*GetAxisCntrlFreezeIAtRmp(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlFreezeIAtRmp(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(
        getAxisCntrlFreezeIAtRmp(motor_axis_no, &iValue));
    }

    /*GetAxisCntrlDeadband(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlDeadband(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlDeadband(motor_axis_no,
                                                                  &fValue));
    }

    /*GetAxisCntrlDeadbandTime(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlDeadbandTime(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisCntrlDeadbandTime(motor_axis_no,
                                                                   &iValue));
    }

    /*GetAxisCntrlIPartHL(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlIPartHL(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlIpartHL(motor_axis_no,
                                                                 &fValue));
    }

    /*GetAxisCntrlIPartLL(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlIPartLL(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlIpartLL(motor_axis_no,
                                                                 &fValue));
    }

    /*GetAxisCntrlOutHL(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlOutHL(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlOutHL(motor_axis_no,
                                                               &fValue));
    }

    /*GetAxisCntrlOutLL(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlOutLL(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlOutLL(motor_axis_no,
                                                               &fValue));
    }

    /*GetAxisCntrlInnerKp(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlInnerKp(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlInnerKp(motor_axis_no,
                                                                 &fValue));
    }

    /*GetAxisCntrlInnerKi(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlInnerKi(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlInnerKi(motor_axis_no,
                                                                 &fValue));
    }

    /*GetAxisCntrlInnerKd(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlInnerKd(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlInnerKd(motor_axis_no,
                                                                 &fValue));
    }

    /*GetAxisCntrlInnerTol(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisCntrlInnerTol(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlInnerTol(motor_axis_no,
                                                                  &fValue));
    }

  }

  /*GetAxisModRange(int nAxis)*/
  nvals = sscanf(myarg_1, "GetAxisModRange(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisModRange(motor_axis_no,
                                                           &fValue));
  }

  /*GetAxisModType(int nAxis)*/
  nvals = sscanf(myarg_1, "GetAxisModType(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisModType(motor_axis_no,
                                                       &iValue));
  }

parse_getaxismon:
  if (!strncmp(myarg_1, "GetAxisMon", 10)) {
    /*GetAxisMonLimitFwdPolarity(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonLimitFwdPolarity(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonLimitFwdPolarity(
                                            motor_axis_no, &iValue));
    }

    /*GetAxisMonLimitBwdPolarity(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonLimitBwdPolarity(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonLimitBwdPolarity(
                                            motor_axis_no, &iValue));
    }

    /*GetAxisMonHomeSwitchPolarity(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonHomeSwitchPolarity(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonHomeSwitchPolarity(
                                            motor_axis_no, &iValue));
    }

    /*GetAxisMonExtHWInterlockPolarity(int nAxis)*/
    nvals = sscanf(myarg_1,
                   "GetAxisMonExtHWInterlockPolarity(%d)",
                   &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonExtHWInterlockPolarity(
                                            motor_axis_no, &iValue));
    }

    /*GetAxisMonEnableAnalogInterlock(int nAxis)*/
    nvals = sscanf(myarg_1,
                   "GetAxisMonEnableAnalogInterlock(%d)",
                   &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonEnableAnalogInterlock(
                                            motor_axis_no, &iValue));
    }

    /*GetAxisMonAnalogInterlockPolarity(int nAxis)*/
    nvals = sscanf(myarg_1,
                   "GetAxisMonAnalogInterlockPolarity(%d)",
                   &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonAnalogInterlockPolarity(
                                            motor_axis_no, &iValue));
    }

    /*GetAxisMonAnalogInterlockRawLimit(int nAxis)*/
    nvals = sscanf(myarg_1,
                   "GetAxisMonAnalogInterlockRawLimit(%d)",
                   &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonAnalogInterlockRawLimit(
                                               motor_axis_no, &fValue));
    }

    /*GetAxisMonAnalogInterlockRawValue(int nAxis)*/
    nvals = sscanf(myarg_1,
                   "GetAxisMonAnalogInterlockRawValue(%d)",
                   &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonAnalogInterlockRawValue(
                                               motor_axis_no, &fValue));
    }

    /*GetAxisMonLatchLimit(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonLatchLimit(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonLatchLimit(motor_axis_no,
                                                               &iValue));
    }

    /*GetAxisMonStopAtAnyLimit(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonStopAtAnyLimit(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonStopAtAnyLimit(motor_axis_no,
                                                                   &iValue));
    }

    /*GetAxisMonAtTargetTol(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonAtTargetTol(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonAtTargetTol(motor_axis_no,
                                                                   &fValue));
    }

    /*GetAxisMonAtTargetTime(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonAtTargetTime(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonAtTargetTime(motor_axis_no,
                                                                 &iValue));
    }

    /*GetAxisMonSlvCtrlDbTol(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonSlvCtrlDbTol(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonSlvCtrlDbTol(
                                               motor_axis_no, &fValue));
    }

    /*GetAxisMonSlvCtrlDbTime(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonSlvCtrlDbTime(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonSlvCtrlDbTime(
                                            motor_axis_no, &iValue));
    }

    /*GetAxisMonEnableAtTargetMon(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonEnableAtTargetMon(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonEnableAtTargetMon(motor_axis_no,
                                                                       &iValue));
    }

    /*GetAxisMonPosLagTol(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonPosLagTol(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonPosLagTol(motor_axis_no,
                                                                 &fValue));
    }

    /*GetAxisMonPosLagTime(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonPosLagTime(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonPosLagTime(motor_axis_no,
                                                               &iValue));
    }

    /*GetAxisMonEnableLagMon(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonEnableLagMon(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonEnableLagMon(motor_axis_no,
                                                                 &iValue));
    }

    /*GetAxisMonMaxVel(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonMaxVel(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonMaxVel(motor_axis_no,
                                                              &fValue));
    }

    /*GetAxisMonEnableMaxVel(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonEnableMaxVel(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonEnableMaxVel(motor_axis_no,
                                                                 &iValue));
    }

    /*GetAxisMonMaxVelDriveILDelay(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonMaxVelDriveILDelay(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonMaxVelDriveILDelay(motor_axis_no,
                                                                       &iValue));
    }

    /*GetAxisMonMaxVelTrajILDelay(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonMaxVelTrajILDelay(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonMaxVelTrajILDelay(motor_axis_no,
                                                                      &iValue));
    }

    /*GetAxisMonEnableVelocityDiff(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonEnableVelocityDiff(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonEnableVelocityDiff(motor_axis_no,
                                                                       &iValue));
    }

    /*GetAxisMonVelDiffTol(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonVelDiffTol(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonVelDiffTol(motor_axis_no,
                                                                  &fValue));
    }

    /*GetAxisMonVelDiffTrajILDelay(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonVelDiffTrajILDelay(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonVelDiffTrajILDelay(motor_axis_no,
                                                                       &iValue));
    }

    /*GetAxisMonVelDiffDriveILDelay(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonVelDiffDriveILDelay(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonVelDiffDriveILDelay(motor_axis_no,
                                                                        &iValue));
    }

    /*GetAxisMonEnableStallMon(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonEnableStallMon(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisMonEnableStallMon(motor_axis_no,
                                                                   &iValue));
    }

    /*GetAxisMonStallMinTimeOut(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonStallMinTimeOut(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonStallMinTimeOut(motor_axis_no,
                                                                       &fValue));
    }

    /*GetAxisMonStallTimeFactor(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonStallTimeFactor(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonStallTimeFactor(motor_axis_no,
                                                                       &fValue));
    }

    /*GetAxisMonStallTimeAct(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonStallTimeAct(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonStallTime(motor_axis_no,
                                                                 &fValue));
    }

    /*GetAxisMonStallAtTime(int nAxis)*/
    nvals = sscanf(myarg_1, "GetAxisMonStallAtTime(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisMonStallAtTime(motor_axis_no,
                                                                    &fValue));
    }

    if (fastGetAxisMon) {
      return 0;
    }
  }

  /*int GetAxisAtHardFwd(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisAtHardFwd(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAtHardFwd(motor_axis_no,
                                                         &iValue));
  }

  /*int GetAxisAtHardBwd(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisAtHardBwd(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAtHardBwd(motor_axis_no,
                                                         &iValue));
  }

  /*int GetAxisAtHome(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisAtHome(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAtHome(motor_axis_no,
                                                      &iValue));
  }

  /*int GetAxisEnableAlarmAtHardLimits(int axis_no);*/
  nvals =
    sscanf(myarg_1, "GetAxisEnableAlarmAtHardLimits(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnableAlarmAtHardLimits(
                                          motor_axis_no, &iValue));
  }

parse_getaxisenc:
  if (!strncmp(myarg_1, "GetAxisEnc", 10) ||
      !strncmp(myarg_1, "GetAxisCntrl", 12)) {
    /*int GetAxisEncSourceType(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncSourceType(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncSource(motor_axis_no,
                                                           &iValue));
    }

    /*int GetAxisEncPosAct(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncPosAct(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncPosAct(motor_axis_no,
                                                              &fValue));
    }

    /*int GetAxisEncVelAct(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncVelAct(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncVelAct(motor_axis_no,
                                                              &fValue));
    }

    /*int GetAxisCntrlError(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisCntrlError(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlError(motor_axis_no,
                                                               &fValue));
    }

    /*int GetAxisCntrlOutPpart(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisCntrlOutPpart(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlOutPpart(motor_axis_no,
                                                                  &fValue));
    }

    /*int GetAxisCntrlOutIpart(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisCntrlOutIpart(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlOutIpart(motor_axis_no,
                                                                  &fValue));
    }

    /*int GetAxisCntrlOutDpart(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisCntrlOutDpart(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlOutDpart(motor_axis_no,
                                                                  &fValue));
    }

    /*int GetAxisCntrlOutFFpart(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisCntrlOutFFpart(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlOutFFpart(motor_axis_no,
                                                                   &fValue));
    }

    /*int GetAxisCntrlOutput(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisCntrlOutput(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisCntrlOutput(motor_axis_no,
                                                                &fValue));
    }

    /*int GetAxisEncScaleNum(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncScaleNum(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncScaleNum(motor_axis_no,
                                                                &fValue));
    }

    /*int GetAxisEncScaleDenom(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncScaleDenom(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncScaleDenom(motor_axis_no,
                                                                  &fValue));
    }

    /*int GetAxisEncBits(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncBits(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncBits(motor_axis_no,
                                                         &iValue));
    }

    /*int GetAxisEncAbsBits(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncMode(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncMode(motor_axis_no, &iValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrCtrl(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPwrCtrl(motor_axis_no, &iValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrSource(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPwrSource(motor_axis_no, &iValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrBackup(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPwrBackup(motor_axis_no, &iValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrDiffTol(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncPwrDiffTol(motor_axis_no, &fValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrEnable(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPwrEnable(motor_axis_no, &iValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrOffDelay(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncPwrOffDelay(motor_axis_no, &fValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrPol(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPwrPol(motor_axis_no, &iValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrState(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPwrState(motor_axis_no, &iValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrDelay(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncPwrDelay(motor_axis_no, &fValue));
    }
    nvals = sscanf(myarg_1, "GetAxisEncPwrTimeout(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncPwrTimeout(motor_axis_no, &fValue));
    }

    nvals = sscanf(myarg_1, "GetAxisEncAbsBits(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncAbsBits(motor_axis_no,
                                                            &iValue));
    }

    /*int GetAxisEncOffset(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncOffset(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncOffset(motor_axis_no,
                                                              &fValue));
    }

    /*int GetAxisEncRawMask(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncRawMask(%d)", &motor_axis_no);

    if (nvals == 1) {
      uint64_t u64Value = 0;
      int errorCode = getAxisEncRawMask(motor_axis_no, &u64Value);
      if (errorCode) {
        cmd_buf_printf(buffer, "Error: %d", errorCode);
        return 0;
      }
      cmd_buf_printf(buffer, "0x%" PRIx64, u64Value);
      return 0;
    }

    /*int GetAxisEncVelFilterSize(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncVelFilterSize(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncVelFilterSize(motor_axis_no,
                                                                  &iValue));
    }

    /*int GetAxisEncVelFilterEnable(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncVelFilterEnable(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncVelFilterEnable(motor_axis_no,
                                                                    &iValue));
    }

    /*int GetAxisEncPosFilterSize(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncPosFilterSize(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPosFilterSize(motor_axis_no,
                                                                  &iValue));
    }

    /*int GetAxisEncPosFilterEnable(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncPosFilterEnable(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPosFilterEnable(motor_axis_no,
                                                                    &iValue));
    }

    /*int GetAxisEncEnableRefAtHome(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncEnableRefAtHome(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncEnableRefAtHome(motor_axis_no,
                                                                    &iValue));
    }

    /*int GetAxisEncLookupTableEnable(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncLookupTableEnable(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncLookupTableEnable(motor_axis_no,
                                                                      &iValue));
    }

    /*int GetAxisEncLookupTableRange(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncLookupTableRange(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncLookupTableRange(motor_axis_no,
                                                                        &fValue));
    }

    /*int GetAxisEncLookupTableScale(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncLookupTableScale(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncLookupTableScale(motor_axis_no,
                                                                        &fValue));
    }

    /*int GetAxisEncDelayCompTime(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncDelayCompTime(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEncDelayCompTime(motor_axis_no,
                                                                     &fValue));
    }

    /*int GetAxisEncDelayCompEnable(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncDelayCompEnable(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncDelayCompEnable(motor_axis_no,
                                                                    &iValue));
    }

    if (fastGetAxisCntrl) {
      return 0;
    }
  }

  /*int GetAxisHomePosition(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisHomePosition(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisHomePos(motor_axis_no,
                                                          &fValue));
  }

  /*int GetAxisHomeSeqId(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisHomeSeqId(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisHomeSeqId(motor_axis_no,
                                                         &iValue));
  }

  /*int GetAxisHomeAcc(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisHomeAcc(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisHomeAcc(motor_axis_no,
                                                          &fValue));
  }

  /*int GetAxisHomeDec(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisHomeDec(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisHomeDec(motor_axis_no,
                                                          &fValue));
  }

  /*int GetAxisHomeVelOffCam(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisHomeVelOffCam(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisHomeVelOffCam(motor_axis_no,
                                                                &fValue));
  }

  /*int GetAxisHomeVelTowardsCam(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisHomeVelTowardsCam(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisHomeVelTowardsCam(motor_axis_no,
                                                                    &fValue));
  }

  /*int GetAxisHomePostMoveEnable(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisHomePostMoveEnable(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisHomePostMoveEnable(motor_axis_no,
                                                                  &iValue));
  }

  /*int GetAxisHomePostMoveTargetPosition(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisHomePostMoveTargetPosition(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisHomePostMoveTargetPosition(
                                           motor_axis_no, &fValue));
  }

parse_getaxisdrv:
  if (!strncmp(myarg_1, "GetAxisDrv", 10)) {
    nvals = sscanf(myarg_1, "GetAxisDrvLookupTableEnable(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvLookupTableEnable(motor_axis_no,
                                                                      &iValue));
    }

    nvals = sscanf(myarg_1, "GetAxisDrvLookupTableRange(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisDrvLookupTableRange(motor_axis_no,
                                                                        &fValue));
    }

    nvals = sscanf(myarg_1, "GetAxisDrvLookupTableScale(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisDrvLookupTableScale(motor_axis_no,
                                                                        &fValue));
    }

    nvals = sscanf(myarg_1, "GetAxisDrvLookupTableValue(%d)", &motor_axis_no);
    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisDrvLookupTableValue(motor_axis_no,
                                                                        &fValue));
    }

    /*int GetAxisDrvMode(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvMode(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvMode(motor_axis_no,
                                                         &iValue));
    }

    /*int GetAxisDrvScaleNum(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvScaleNum(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisDrvScaleNum(motor_axis_no,
                                                                &fValue));
    }

    /*int GetAxisDrvScaleDenom(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvScaleDenom(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisDrvScaleDenom(motor_axis_no,
                                                                  &fValue));
    }

    /*int GetAxisDrvVelSetRaw(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvVelSetRaw(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvVelSetRaw(motor_axis_no,
                                                              &iValue));
    }

    /*int GetAxisDrvEnable(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvEnable(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvEnable(motor_axis_no,
                                                          &iValue));
    }

    /*int GetAxisDrvEnabled(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvEnabled(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvEnabled(motor_axis_no,
                                                           &iValue));
    }

    /*int GetAxisDrvBrakeEnable(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvBrakeEnable(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvBrakeEnable(motor_axis_no,
                                                                &iValue));
    }

    /*int GetAxisDrvBrakeOpenDelayTime(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvBrakeOpenDelayTime(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvBrakeOpenDelayTime(
                                            motor_axis_no, &iValue));
    }

    /*int GetAxisDrvBrakeCloseAheadTime(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvBrakeCloseAheadTime(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvBrakeCloseAheadTime(
                                            motor_axis_no, &iValue));
    }

    /*int GetAxisDrvReduceTorqueEnable(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisDrvReduceTorqueEnable(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisDrvReduceTorqueEnable(
                                            motor_axis_no, &iValue));
    }

    if (fastGetAxisDrv) {
      return 0;
    }
  }

  if (!strncmp(myarg_1, "GetAxisEnc", 10)) {
    /*int GetAxisEncPrimaryIndex(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncPrimaryIndex(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncPrimaryIndex(motor_axis_no,
                                                                 &iValue));
    }

  }

  /*int GetAxisEnablePos(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisEnablePos(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnablePos(motor_axis_no,
                                                         &iValue));
  }

  /*int GetAxisEnableConstVel(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisEnableConstVel(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnableConstVel(motor_axis_no,
                                                              &iValue));
  }

  /*int GetAxisEnableHome(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisEnableHome(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnableHome(motor_axis_no,
                                                          &iValue));
  }

  /*int GetAxisAllowSourceChangeWhenEnabled(int axis_no);*/
  nvals = sscanf(myarg_1,
                 "GetAxisAllowSourceChangeWhenEnabled(%d)",
                 &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAllowSourceChangeWhenEnabled(
                                          motor_axis_no, &iValue));
  }

  /*int GetAxisSrcChgEn(int axis_no);*/
  nvals = sscanf(myarg_1,
                 "GetAxisSrcChgEn(%d)",
                 &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAllowSourceChangeWhenEnabled(
                                          motor_axis_no, &iValue));
  }

  /*int GetAxisAutoEnableTimeout(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisAutoEnableTimeout(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisAutoEnableTimeout(
                                           motor_axis_no, &fValue));
  }

  /*int GetAxisEnableAutoEnable(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisEnableAutoEnable(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnableAutoEnable(
                                        motor_axis_no, &iValue));
  }

  /*int GetAxisAutoDisableAfterTime(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisAutoDisableAfterTime(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisAutoDisableAfterTime(
                                           motor_axis_no, &fValue));
  }

  /*int GetAxisEnableAutoDisable(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisEnableAutoDisable(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnableAutoDisable(
                                        motor_axis_no, &iValue));
  }

  /*int GetAxisAutoDisableAtTgtLtch(int axis_no);*/
  nvals = sscanf(myarg_1,
                 "GetAxisAutoDisableAtTgtLtch(%d)",
                 &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAutoDisableAtTgtLtch(
                                        motor_axis_no, &iValue));
  }

  /*double GetMstSlvAtTgtTimeout(int smIndex);*/
  nvals = sscanf(myarg_1, "GetMstSlvAtTgtTimeout(%d)", &iValue);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getMasterSlaveSMMasterAtTargetTimeout(
                                           iValue, &fValue));
  }

  nvals = sscanf(myarg_1, "GetAxisAutoExec(%d)", &motor_axis_no);
  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAutoExecuteOnTargetPos(motor_axis_no, &iValue));
  }

  nvals = sscanf(myarg_1, "GetAxisAutoExecuteOnTargetPos(%d)", &motor_axis_no);
  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAutoExecuteOnTargetPos(motor_axis_no, &iValue));
  }

  /*int GetAxisTweakDist(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisTweakDist(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisTweakDist(motor_axis_no,
                                                            &fValue));
  }

  if (!strncmp(myarg_1, "GetAxisEnc", 10)) {
    /*int GetAxisEncConfigIndex(int axis_no);*/
    nvals = sscanf(myarg_1, "GetAxisEncConfigIndex(%d)", &motor_axis_no);

    if (nvals == 1) {
      SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncConfigIndex(motor_axis_no,
                                                                &iValue));
    }

  }

  ///*int GetAxisEncHomeIndex(int axis_no);*/
  // nvals = sscanf(myarg_1, "GetAxisEncHomeIndex(%d)", &motor_axis_no);
  //
  // if (nvals == 1) {
  //  SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEncHomeIndex(motor_axis_no,
  //                                                          &iValue));
  // }

  /*int GetAxisAcc(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisAcc(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisAcceleration(motor_axis_no,
                                                               &fValue));
  }

  /*int GetAxisDec(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisDec(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisDeceleration(motor_axis_no,
                                                               &fValue));
  }

  /*int GetAxisVel(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisVel(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisTargetVel(motor_axis_no,
                                                            &fValue));
  }

  /*int GetAxisEmergDeceleration(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisEmergDeceleration(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisEmergDeceleration(motor_axis_no,
                                                                    &fValue));
  }

  /*int GetAxisJerk(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisJerk(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisJerk(motor_axis_no,
                                                       &fValue));
  }

  /*int GetAxisJogVel(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisJogVel(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisJogVel(motor_axis_no,
                                                         &fValue));
  }

  /*int GetAxisSoftLimitPosBwd(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisSoftLimitPosBwd(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisSoftLimitPosBwd(motor_axis_no,
                                                                  &fValue));
  }

  /*int GetAxisSoftLimitPosFwd(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisSoftLimitPosFwd(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_DOUBLE(getAxisSoftLimitPosFwd(motor_axis_no,
                                                                  &fValue));
  }

  /*int GetAxisEnableSoftLimitBwd(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisEnableSoftLimitBwd(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnableSoftLimitBwd(motor_axis_no,
                                                                  &iValue));
  }

  /*int GetAxisEnableSoftLimitFwd(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisEnableSoftLimitFwd(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisEnableSoftLimitFwd(motor_axis_no,
                                                                  &iValue));
  }

  /*int GetAxisTrajSourceType(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisTrajSourceType(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisTrajSource(motor_axis_no,
                                                          &iValue));
  }

  /*int GetAxisAllowCommandsFromPLC(int axis_no);*/
  nvals = sscanf(myarg_1,
                 "GetAxisAllowCommandsFromPLC(%d)",
                 &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisAllowCommandsFromPLC(
                                          motor_axis_no, &iValue));
  }

  /*int GetAxisPLCEnable(int axis_no);*/
  nvals =
    sscanf(myarg_1, "GetAxisPLCEnable(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisPLCEnable(
                                          motor_axis_no, &iValue));
  }

  /*int GetAxisPLCEncVelFilterEnable(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisPLCEncVelFilterEnable(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisPLCEncVelFilterEnable(motor_axis_no,
                                                                     &iValue));
  }

  /*int GetAxisPLCEncVelFilterSize(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisPLCEncVelFilterSize(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisPLCEncVelFilterSize(motor_axis_no,
                                                                   &iValue));
  }

  /*int GetAxisPLCTrajVelFilterEnable(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisPLCTrajVelFilterEnable(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisPLCTrajVelFilterEnable(motor_axis_no,
                                                                      &iValue));
  }

  /*int GetAxisPLCTrajVelFilterSize(int axis_no);*/
  nvals = sscanf(myarg_1, "GetAxisPLCTrajVelFilterSize(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getAxisPLCTrajVelFilterSize(motor_axis_no,
                                                                    &iValue));
  }

  /*GetPLCEnable(int plcIndex)*/
  nvals = sscanf(myarg_1, "GetPLCEnable(%d)", &iValue2);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getPLCEnable(iValue2, &iValue));
  }

  /*int GetAxisPLCExpr(int axis_no);   */
  nvals = sscanf(myarg_1, "GetAxisPLCExpr(%d)", &iValue);

  if (nvals == 1) {
    char *retBuf = cPlcExprBuffer;
    int   error  = 0;
    char *expr   = (char *)getAxisPLCExpr(iValue, &error);

    if (error) {
      cmd_buf_printf(buffer, "Error: %d", error);
      return 0;
    }

    int length = strlen(expr);

    if (length >= ECMC_CMD_MAX_SINGLE_CMD_LENGTH) {
      cmd_buf_printf(buffer, "Error: %d", ERROR_MAIN_PARSER_CMD_TO_LONG);
      return 0;
    }

    memcpy(retBuf, expr, length + 1);

    // Change all | to ; (since ; is used as command
    // delimiter in communication)
    size_t strLen = strlen(retBuf);
    size_t i      = 0;

    for (i = 0; i < strLen; i++) {
      if (retBuf[i] == ';') {
        retBuf[i] = TRANSFORM_EXPR_LINE_END_CHAR;
      }
    }

    cmd_buf_printf(buffer, "%s", retBuf);
    return 0;
  }

  /*int GetPLCExpr(int axis_no);   */
  nvals = sscanf(myarg_1, "GetPLCExpr(%d)", &iValue);

  if (nvals == 1) {
    char *retBuf = cPlcExprBuffer;
    int   error  = 0;
    char *expr   = (char *)getPLCExpr(iValue, &error);

    if (error) {
      cmd_buf_printf(buffer, "Error: %d", error);
      return 0;
    }

    if (strlen(expr) >= ECMC_CMD_MAX_SINGLE_CMD_LENGTH) {
      cmd_buf_printf(buffer, "Error: %d", ERROR_MAIN_PARSER_CMD_TO_LONG);
      return 0;
    }

    memcpy(retBuf, expr, strlen(expr) + 1);

    // Change all | to ; (since ; is used as command
    // delimiter in communication)
    size_t strLen = strlen(retBuf);
    size_t i      = 0;

    for (i = 0; i < strLen; i++) {
      if (retBuf[i] == ';') {
        retBuf[i] = TRANSFORM_EXPR_LINE_END_CHAR;
      }
    }

    cmd_buf_printf(buffer, "%s", retBuf);
    return 0;
  }


  if (!strncmp(myarg_1, "GetAxisEnc", 10)) {
    /*GetAxisEncPosRaw(int axisIndex)*/
    nvals = sscanf(myarg_1, "GetAxisEncPosRaw(%d)", &iValue);

    if (nvals == 1) {
      int64_t iTemp;
      int     error = getAxisEncPosRaw(iValue, &iTemp);

      if (error) {
        cmd_buf_printf(buffer, "Error: %d", error);
        return 0;
      }
      cmd_buf_printf(buffer, "%" PRId64, iTemp);
      return 0;
    }

    if (fastGetAxisEnc) {
      return 0;
    }
  }

  if (fastGetAxisAny) {
    return 0;
  }

  /*int MoveAbsolutePosition(int axisIndex,double positionSet,
  double velocitySet, double accelerationSet, double decelerationSet);*/
  nvals = sscanf(myarg_1,
                 "MoveAbsolutePosition(%d,%lf,%lf,%lf,%lf)",
                 &iValue,
                 &dValue1,
                 &dValue2,
                 &dValue3,
                 &dValue4);

  if (nvals == 5) {
    SEND_OK_OR_ERROR_AND_RETURN(moveAbsolutePosition(iValue, dValue1, dValue2,
                                                     dValue3, dValue4));
  }

  /*int MoveRelativePosition(int axisIndex,double positionSet,
  double velocitySet, double accelerationSet, double decelerationSet);*/
  nvals = sscanf(myarg_1,
                 "MoveRelativePosition(%d,%lf,%lf,%lf,%lf)",
                 &iValue,
                 &dValue1,
                 &dValue2,
                 &dValue3,
                 &dValue4);

  if (nvals == 5) {
    SEND_OK_OR_ERROR_AND_RETURN(moveRelativePosition(iValue, dValue1, dValue2,
                                                     dValue3, dValue4));
  }

  /*int MoveVelocity(int axisIndex,double velocitySet,
  double accelerationSet, double decelerationSet);*/
  nvals = sscanf(myarg_1,
                 "MoveVelocity(%d,%lf,%lf,%lf)",
                 &iValue,
                 &dValue1,
                 &dValue2,
                 &dValue3);

  if (nvals == 4) {
    SEND_OK_OR_ERROR_AND_RETURN(moveVelocity(iValue, dValue1, dValue2,
                                             dValue3));
  }

  /*int StopMotion(int axisIndex, int killAmplifier);*/
  nvals = sscanf(myarg_1, "StopMotion(%d,%d)", &iValue, &iValue2);

  if (nvals == 2) {
    SEND_OK_OR_ERROR_AND_RETURN(stopMotion(iValue, iValue2));
  }

  /*int StopMotion(int axisIndex);*/
  nvals = sscanf(myarg_1, "StopMotion(%d)", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(stopMotion(iValue, 0));
  }

  /*int GetStorageDataIndex(int axis_no)*/
  nvals = sscanf(myarg_1, "GetStorageDataIndex(%d)", &motor_axis_no);

  if (nvals == 1) {
    SEND_RESULT_OR_ERROR_AND_RETURN_INT(getStorageDataIndex(motor_axis_no,
                                                            &iValue));
  }

  /*int ReadDataStorage(int storageIndex);*/
  nvals = sscanf(myarg_1, "ReadDataStorage(%d)", &iValue);

  if (nvals == 1) {
    double *bufferdata = NULL;
    int     size       = 0;
    int     error      = readStorageBuffer(iValue, &bufferdata, &size);

    if (error) {
      cmd_buf_printf(buffer, "Error: %d", error);
      return 0;
    }

    if (!bufferdata) {
      cmd_buf_printf(buffer, "Error: %d",
                     ECMC_PARSER_READ_STORAGE_BUFFER_DATA_NULL);
      return 0;
    }

    // Write ascii array delimited with ','
    cmd_buf_printf(buffer, "ReadDataStorage(%d)=", iValue);
    int i = 0;

    for (i = 0; i < size; i++) {
      if (i < size - 1) {
        cmd_buf_printf(buffer, "%lf,", bufferdata[i]);  // Data and comma
      } else {
        cmd_buf_printf(buffer, "%lf", bufferdata[i]);  // No comma for last entry
      }
    }

    return 0;
  }

  /*int WriteStorageBuffer(int axisIndex)=0,0,0,0*/
  nvals = sscanf(myarg_1, "WriteDataStorage(%d)=", &iValue);

  if (nvals == 1) {
    setDataStorageCurrentDataIndex(iValue, 0);  // Start to fill from first index in buffer
    SEND_OK_OR_ERROR_AND_RETURN(appendAsciiDataToStorageBuffer(iValue,
                                                               myarg_1));
  }

  /*int AppendDataStorage(int axisIndex)=0,0,0,0*/
  nvals = sscanf(myarg_1, "AppendDataStorage(%d)=", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(appendAsciiDataToStorageBuffer(iValue,
                                                               myarg_1));
  }

  if (!strcmp(myarg_1, "EcPrintAllHardware()")) {
    SEND_OK_OR_ERROR_AND_RETURN(ecPrintAllHardware());
  }

  nvals = sscanf(myarg_1, "EcPrintSlaveConfig(%d)=", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(ecPrintSlaveConfig(iValue));
  }

  nvals = sscanf(myarg_1, "EcPrintControlTiming(%d,%d)=", &iValue, &iValue2);

  if (nvals == 2) {
    SEND_OK_OR_ERROR_AND_RETURN(ecPrintControlTiming(iValue, iValue2));
  }

  nvals = sscanf(myarg_1, "AxisTouchProbeArm(%d,%d,%d)=",
                 &iValue, &iValue2, &iValue3);

  if (nvals == 3) {
    SEND_OK_OR_ERROR_AND_RETURN(
      axisTouchProbeArm(iValue, iValue2, iValue3));
  }

  nvals = sscanf(myarg_1, "AxisPrintTouchProbe(%d,%d)=",
                 &iValue, &iValue2);

  if (nvals == 2) {
    SEND_OK_OR_ERROR_AND_RETURN(axisPrintTouchProbe(iValue, iValue2));
  }

  nvals = sscanf(myarg_1, "AxisPositionCompareArm(%d,%lf,%d,%" SCNu64 ")=",
                 &iValue, &fValue, &iValue2, &u64Value);

  if (nvals == 4) {
    SEND_OK_OR_ERROR_AND_RETURN(
      axisPositionCompareArm(iValue, fValue, iValue2, u64Value));
  }

  nvals = sscanf(myarg_1, "AxisPositionCompareCancel(%d)=", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(axisPositionCompareCancel(iValue));
  }

  nvals = sscanf(myarg_1, "AxisPrintPositionCompare(%d)=", &iValue);

  if (nvals == 1) {
    SEND_OK_OR_ERROR_AND_RETURN(axisPrintPositionCompare(iValue));
  }

  /* if we come here, we do not understand the command */
  SEND_OK_OR_ERROR_AND_RETURN(ERROR_MAIN_PARSER_UNKOWN_CMD);
}

/* Only local IOC-shell configuration calls this entry point. Origin is an
 * argument, not mutable global state that another request could overwrite. */
int motorHandleOneArg(const char *myarg_1, ecmcOutputBufferType *buffer) {
  return motorHandleOneArgWithOrigin(myarg_1, buffer, 0);
}

/*int ecmcCmdParser(int             argc,
            const char           *argv[],
            const char           *sepv[],
            ecmcOutputBufferType *buffer) {*/
int ecmcCmdParser(const char           *cmdline,
                  int                   inLen,
                  ecmcOutputBufferType *buffer) {
  int   cmdCounter = 0;
  int   multiCmd   = 0;
  int   done       = 0;
  char *nextStart  = (char *)cmdline;
  char *nextEnd    = strchr(nextStart, ';'); // check if multline

  if (nextEnd) {
    multiCmd = 1;
  }
  char *nextCmd = (char *)cmdline;

  while (!done) {
    if (nextEnd) {
      if ((size_t)(nextEnd - nextStart) >= sizeof(cOneCommand)) {
        RETURN_ERROR_OR_DIE(buffer,
                            ERROR_MAIN_PARSER_CMD_TO_LONG,
                            "%s/%s:%d command segment too long.\n",
                            __FILE__,
                            __FUNCTION__,
                            __LINE__);
      }
      memcpy(cOneCommand, nextStart, nextEnd - nextStart);
      cOneCommand[nextEnd - nextStart] = '\0';
      nextCmd                          = cOneCommand; // Use local buffer
    } else {   // Only one cmd
      nextCmd  = nextStart;
      multiCmd = 0;
      done     = 1;
    }
    int errorCode = motorHandleOneArgWithOrigin(nextCmd, buffer, 1);
    cmdCounter++;

    if (errorCode) {
      RETURN_ERROR_OR_DIE(buffer,
                          errorCode,
                          "%s/%s:%d motorHandleOneArg returned errorcode: %d\n",
                          __FILE__,
                          __FUNCTION__,
                          __LINE__,
                          errorCode);
    }

    if (multiCmd) {
      cmd_buf_printf(buffer, "%s", ";");

      if (strlen(nextEnd) > 1) {
        nextStart = nextEnd + 1;
        nextEnd   = strchr(nextStart, ';'); // check if multline
      } else {
        done = 1;
      }
    } else {
      done = 1;
    }
  }

  return 0;
}

/******************************************************************************/
