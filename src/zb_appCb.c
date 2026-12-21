/********************************************************************************************************
 * @file    zb_appCb.c
 *
 * @brief   This is the source file for zb_appCb
 *
 * @author  Zigbee Group
 * @date    2021
 *
 * @par     Copyright (c) 2021, Telink Semiconductor (Shanghai) Co., Ltd. ("TELINK")
 *			All rights reserved.
 *
 *          Licensed under the Apache License, Version 2.0 (the "License");
 *          you may not use this file except in compliance with the License.
 *          You may obtain a copy of the License at
 *
 *              http://www.apache.org/licenses/LICENSE-2.0
 *
 *          Unless required by applicable law or agreed to in writing, software
 *          distributed under the License is distributed on an "AS IS" BASIS,
 *          WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *          See the License for the specific language governing permissions and
 *          limitations under the License.
 *
 *******************************************************************************************************/
/**********************************************************************
 * INCLUDES
 */
#include "app_main.h"
#include "zb_api.h"

/**********************************************************************
 * LOCAL CONSTANTS
 */
#define DEBUG_HEART     0
#define NWK_WATCHDOG_PROBE_INTERVAL_MS    (60 * 1000)
#define NWK_WATCHDOG_PROBE_TIMEOUT_MS     (10 * 1000)
#define NWK_WATCHDOG_REJOIN_FAILURES      3
#define NWK_WATCHDOG_RESET_FAILURES      6

/**********************************************************************
 * TYPEDEFS
 */


/**********************************************************************
 * LOCAL FUNCTIONS
 */
void zb_bdbInitCb(uint8_t status, uint8_t joinedNetwork);
void zb_bdbCommissioningCb(uint8_t status, void *arg);
void zb_bdbIdentifyCb(uint8_t endpoint, uint16_t srcAddr, uint16_t identifyTime);

/**********************************************************************
 * GLOBAL VARIABLES
 */
bdb_appCb_t g_zbBdbCb = {
    zb_bdbInitCb,
    zb_bdbCommissioningCb,
    zb_bdbIdentifyCb,
    NULL
};

#ifdef ZCL_OTA
ota_callBack_t app_otaCb = {
    app_otaProcessMsgHandler,
};
#endif

/**********************************************************************
 * LOCAL VARIABLES
 */
u32 heartInterval = 0;

#if DEBUG_HEART
ev_timer_event_t *heartTimerEvt = NULL;
#endif
ev_timer_event_t *steerTimerEvt = NULL;
static ev_timer_event_t *nwkWatchdogProbeEvt = NULL;
static ev_timer_event_t *nwkWatchdogTimeoutEvt = NULL;
static u8 nwkWatchdogFailures = 0;
static u8 nwkWatchdogSeqNum = 0;
static bool nwkWatchdogProbePending = false;
static bool nwkWatchdogRejoinRequested = false;

static s32 nwkWatchdogProbeCb(void *arg);
static s32 nwkWatchdogTimeoutCb(void *arg);
static void nwkWatchdogResponseCb(void *arg);

static void nwkWatchdogStart(void)
{
    if (!nwkWatchdogProbeEvt) {
        nwkWatchdogProbeEvt = TL_ZB_TIMER_SCHEDULE(
                nwkWatchdogProbeCb, NULL, NWK_WATCHDOG_PROBE_INTERVAL_MS);
#if UART_PRINTF_MODE
        if (!nwkWatchdogProbeEvt) {
            printf("Zigbee watchdog timer could not be scheduled\r\n");
        }
#endif
    }
}

static void nwkWatchdogMarkHealthy(void)
{
    nwkWatchdogFailures = 0;
    nwkWatchdogRejoinRequested = false;
    nwkWatchdogProbePending = false;

    if (nwkWatchdogTimeoutEvt) {
        TL_ZB_TIMER_CANCEL(&nwkWatchdogTimeoutEvt);
    }
}

static void nwkWatchdogRecordFailure(void)
{
    if (zb_isDeviceFactoryNew()) {
        return;
    }

    if (nwkWatchdogFailures < NWK_WATCHDOG_RESET_FAILURES) {
        nwkWatchdogFailures++;
    }

#if UART_PRINTF_MODE
    printf("Zigbee watchdog failure %u/%u\r\n",
            nwkWatchdogFailures, NWK_WATCHDOG_RESET_FAILURES);
#endif

    if (nwkWatchdogFailures >= NWK_WATCHDOG_REJOIN_FAILURES &&
            !nwkWatchdogRejoinRequested) {
        nwkWatchdogRejoinRequested = true;
        u8 status = zb_rejoinReq(zb_apsChannelMaskGet(), g_bdbAttrs.scanDuration);
#if UART_PRINTF_MODE
        if (status != ZDO_SUCCESS) {
            printf("Zigbee watchdog rejoin request failed: 0x%02x\r\n", status);
        }
#else
        (void)status;
#endif
    }

    if (nwkWatchdogFailures >= NWK_WATCHDOG_RESET_FAILURES) {
#if UART_PRINTF_MODE
        printf("Zigbee watchdog restarting device\r\n");
#endif
        SYSTEM_RESET();
    }
}

static s32 nwkWatchdogTimeoutCb(void *arg)
{
    nwkWatchdogTimeoutEvt = NULL;
    if (nwkWatchdogProbePending) {
        nwkWatchdogProbePending = false;
        nwkWatchdogRecordFailure();
    }

    return -1;
}

static void nwkWatchdogResponseCb(void *arg)
{
    zdo_zdpDataInd_t *response = (zdo_zdpDataInd_t *)arg;

    if (!nwkWatchdogProbePending || response->seq_num != nwkWatchdogSeqNum) {
        return;
    }

    nwkWatchdogProbePending = false;
    if (nwkWatchdogTimeoutEvt) {
        TL_ZB_TIMER_CANCEL(&nwkWatchdogTimeoutEvt);
    }

    if (response->src_addr == 0x0000 && response->status == ZDO_SUCCESS) {
        nwkWatchdogMarkHealthy();
    } else {
        nwkWatchdogRecordFailure();
    }
}

static s32 nwkWatchdogProbeCb(void *arg)
{
    if (zb_isDeviceFactoryNew()) {
        nwkWatchdogProbeEvt = NULL;
        return -1;
    }

    if (nwkWatchdogProbePending) {
        return NWK_WATCHDOG_PROBE_INTERVAL_MS;
    }

    if (!zb_isDeviceJoinedNwk()) {
        nwkWatchdogRecordFailure();
        return NWK_WATCHDOG_PROBE_INTERVAL_MS;
    }

    zdo_node_descriptor_req_t request = {0};
    u8 seqNum = 0;
    request.nwk_addr_interest = 0x0000;

    if (zb_zdoNodeDescReq(0x0000, &request, &seqNum, nwkWatchdogResponseCb) != ZDO_SUCCESS) {
        nwkWatchdogRecordFailure();
        return NWK_WATCHDOG_PROBE_INTERVAL_MS;
    }

    nwkWatchdogSeqNum = seqNum;
    nwkWatchdogProbePending = true;
    nwkWatchdogTimeoutEvt = TL_ZB_TIMER_SCHEDULE(
            nwkWatchdogTimeoutCb, NULL, NWK_WATCHDOG_PROBE_TIMEOUT_MS);
    if (!nwkWatchdogTimeoutEvt) {
        nwkWatchdogProbePending = false;
        nwkWatchdogRecordFailure();
    }

    return NWK_WATCHDOG_PROBE_INTERVAL_MS;
}

/**********************************************************************
 * FUNCTIONS
 */
#if DEBUG_HEART
static s32 heartTimerCb(void *arg)
{
    if (heartInterval == 0) {
        heartTimerEvt = NULL;
        return -1;
    }

    gpio_toggle(LED_POWER);

    return heartInterval;
}
#endif

s32 app_bdbNetworkSteerStart(void *arg)
{
    bdb_networkSteerStart();

    steerTimerEvt = NULL;
    return -1;
}

#if FIND_AND_BIND_SUPPORT
s32 app_bdbFindAndBindStart(void *arg)
{
    bdb_findAndBindStart(BDB_COMMISSIONING_ROLE_TARGET);

    return -1;
}
#endif

/*********************************************************************
 * @fn      zb_bdbInitCb
 *
 * @brief   application callback for bdb initiation
 *
 * @param   status - the status of bdb init BDB_INIT_STATUS_SUCCESS or BDB_INIT_STATUS_FAILURE
 *
 * @param   joinedNetwork  - 1: node is on a network, 0: node isn't on a network
 *
 * @return  None
 */
void zb_bdbInitCb(uint8_t status, uint8_t joinedNetwork)
{
    //printf("bdbInitCb: sta = %x, joined = %x\n", status, joinedNetwork);

    if (status == BDB_INIT_STATUS_SUCCESS) {
        /*
         * start bdb commissioning
         * */
        if (joinedNetwork) {
            heartInterval = 1000;

            g_appCtx.net_steer_start = false;
            nwkWatchdogStart();
            light_blink_stop();
            light_blink_start(1, 2000, 200);

#ifdef ZCL_OTA
            ota_queryStart(OTA_PERIODIC_QUERY_INTERVAL);
#endif
        } else {
            heartInterval = 500;

#if (!ZBHCI_EN)
            uint16_t jitter = 0;
            do {
                jitter = zb_random() % 0x0fff;
            } while (jitter == 0);

            if (steerTimerEvt) {
                TL_ZB_TIMER_CANCEL(&steerTimerEvt);
            }
            steerTimerEvt = TL_ZB_TIMER_SCHEDULE(app_bdbNetworkSteerStart, NULL, jitter + 1500); // BAG, min 1.5sec
#endif
        }
    } else {
        heartInterval = 200;
    }

#if DEBUG_HEART
    if (heartTimerEvt) {
        TL_ZB_TIMER_CANCEL(&heartTimerEvt);
    }
    heartTimerEvt = TL_ZB_TIMER_SCHEDULE(heartTimerCb, NULL, heartInterval);
#endif
}

/*********************************************************************
 * @fn      zb_bdbCommissioningCb
 *
 * @brief   application callback for bdb commissioning
 *
 * @param   status - the status of bdb commissioning
 *
 * @param   arg
 *
 * @return  None
 */
void zb_bdbCommissioningCb(uint8_t status, void *arg)
{
//    printf("bdbCommCb: sta = %x\r\n", status);

    switch (status) {
    case BDB_COMMISSION_STA_SUCCESS:
        heartInterval = 1000;

        g_appCtx.net_steer_start = false;
        nwkWatchdogMarkHealthy();
        nwkWatchdogStart();

        light_blink_stop();
        light_blink_start(1, 2000, 200);

        if (steerTimerEvt) {
            TL_ZB_TIMER_CANCEL(&steerTimerEvt);
        }

#ifdef ZCL_OTA
        ota_queryStart(OTA_PERIODIC_QUERY_INTERVAL);
#endif

#if FIND_AND_BIND_SUPPORT
        if (!gLightCtx.bdbFindBindFlg) {
            gLightCtx.bdbFindBindFlg = TRUE;
            TL_ZB_TIMER_SCHEDULE(app_bdbFindAndBindStart, NULL, 1000);
        }
#endif
        break;
    case BDB_COMMISSION_STA_IN_PROGRESS:
        break;
    case BDB_COMMISSION_STA_NOT_AA_CAPABLE:
        break;
    case BDB_COMMISSION_STA_NO_NETWORK:
    case BDB_COMMISSION_STA_TCLK_EX_FAILURE:
    case BDB_COMMISSION_STA_TARGET_FAILURE:
        {
            uint16_t jitter = 0;
            do {
                // jitter = zb_random() % 5000; // % 0x2710; // BAG
                jitter = zb_random() % 0x7fff; // % 0x2710; // BAG
            } while (jitter < 1000);

            if (steerTimerEvt) {
                TL_ZB_TIMER_CANCEL(&steerTimerEvt);
            }
            steerTimerEvt = TL_ZB_TIMER_SCHEDULE(app_bdbNetworkSteerStart, NULL, jitter + 1500); // +1.5sec BAG
        }
        break;
    case BDB_COMMISSION_STA_FORMATION_FAILURE:
        break;
    case BDB_COMMISSION_STA_NO_IDENTIFY_QUERY_RESPONSE:
        break;
    case BDB_COMMISSION_STA_BINDING_TABLE_FULL:
        break;
    case BDB_COMMISSION_STA_NO_SCAN_RESPONSE:
        break;
    case BDB_COMMISSION_STA_NOT_PERMITTED:
        break;
    case BDB_COMMISSION_STA_PARENT_LOST: // BAG
    	zb_rejoinReq(zb_apsChannelMaskGet(), g_bdbAttrs.scanDuration);
	break;
    case BDB_COMMISSION_STA_REJOIN_FAILURE:
        zb_rejoinReq(zb_apsChannelMaskGet(), g_bdbAttrs.scanDuration);
	if ( ((relay_settings.status_onoff[0] == RELAY_OFF && relay_settings.startUpOnOff[0] == ZCL_START_UP_ONOFF_SET_ONOFF_TO_OFF)
		|| (relay_settings.status_onoff[0] == RELAY_ON && relay_settings.startUpOnOff[0] == ZCL_START_UP_ONOFF_SET_ONOFF_TO_ON)
		|| ( relay_settings.status_onoff[0] == ZCL_START_UP_ONOFF_SET_ONOFF_TO_PREVIOUS)
		) && ((zb_random() % 10) == 5)
			) {
		start_reboot();	// bag reboot when rejoin failed
	}
        break;
    case BDB_COMMISSION_STA_FORMATION_DONE:
#ifndef ZBHCI_EN
        tl_zbMacChannelSet(DEFAULT_CHANNEL);  //set default channel
#endif
        break;
    default:
        break;
    }
}

void zb_bdbIdentifyCb(uint8_t endpoint, uint16_t srcAddr, uint16_t identifyTime)
{
#if FIND_AND_BIND_SUPPORT
    extern void app_zclIdentifyCmdHandler(uint8_t endpoint, uint16_t srcAddr, uint16_t identifyTime);
    app_zclIdentifyCmdHandler(endpoint, srcAddr, identifyTime);
#endif
}

#ifdef ZCL_OTA
void app_otaProcessMsgHandler(uint8_t evt, uint8_t status)
{
    if (evt == OTA_EVT_START) {
        if (status == ZCL_STA_SUCCESS) {

        } else {

        }
    } else if (evt == OTA_EVT_COMPLETE) {
        if (status == ZCL_STA_SUCCESS) {
            ota_mcuReboot();
        } else {
            ota_queryStart(OTA_PERIODIC_QUERY_INTERVAL);
        }
    }
}
#endif

s32 app_softReset(void *arg)
{
    SYSTEM_RESET();

    return -1;
}

/*********************************************************************
 * @fn      app_leaveCnfHandler
 *
 * @brief   Handler for ZDO Leave Confirm message.
 *
 * @param   pRsp - parameter of leave confirm
 *
 * @return  None
 */
void app_leaveCnfHandler(nlme_leave_cnf_t *pLeaveCnf)
{

//    printf("app_leaveCnfHandler\r\n");

    if(pLeaveCnf->status == SUCCESS) {

        if (!g_appCtx.net_steer_start) {
            relay_settints_default();
            energy_remove();
        }

        zb_deviceFactoryNewSet(true);

        heartInterval = 500;

#if (!ZBHCI_EN)
        uint16_t jitter = 0;
        do {
            jitter = zb_random() % 0x0fff;
        } while (jitter == 0);

        if (steerTimerEvt) {
            TL_ZB_TIMER_CANCEL(&steerTimerEvt);
        }
        steerTimerEvt = TL_ZB_TIMER_SCHEDULE(app_bdbNetworkSteerStart, NULL, jitter);
#endif

        if (!g_appCtx.net_steer_start) light_blink_start(90, 250, 750);
    }
}

/*********************************************************************
 * @fn      app_leaveIndHandler
 *
 * @brief   Handler for ZDO leave indication message.
 *
 * @param   pInd - parameter of leave indication
 *
 * @return  None
 */
void app_leaveIndHandler(nlme_leave_ind_t *pLeaveInd)
{

}

bool app_nwkUpdateIndicateHandler(nwkCmd_nwkUpdate_t *pNwkUpdate){
    return FAILURE;
}

