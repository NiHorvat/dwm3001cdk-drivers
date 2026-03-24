

// ------------------------SIT LIBRARY------------------------
#include <sit/sit.h>
#include <sit/sit_device.h>
#include <sit/sit_distance.h>
#include <sit/sit_config.h>
#include <sit/sit_utils.h>
#include <sit_led/sit_led.h>

// ------------------------ QORVO/DECAWAVE DRIVERS ------------------------
#include "deca_device_api.h"

// ------------------------ ZEPHYR LIBRARIES ------------------------
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

// ------------------------ CUSTOM INCLUDE DRIVERS ------------------------
#include "data_struct.h"



// ------------------------ CONST DEFINES ------------------------

#define APP_NAME "SIMPLE DS-TWR Responder EXAMPLE\n"

/* Inter-ranging delay period, in milliseconds. */
#define RNG_DELAY_MS 1000

/* Default antenna delay values for 64 MHz PRF. See NOTE 2 below. */
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

#define POLL_RX_TO_RESP_TX_DLY_UUS_T 900
#define RESP_TX_TO_FINAL_RX_DLY_UUS_T 600
#define FINAL_RX_TIMEOUT_T 1200
#define PRE_TIMEOUT 5


// ------------------------ GOOFY DEFINES ------------------------

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);


// ------------------------ FUNCTION DECLARATIONS ------------------------


static inline void ranging_response();


// ------------------------ GLOBAL VARIABLES ------------------------

uint8_t frame_sequenz = 0;

uint8_t responder_id = 5;






// ------------------------ FUNCTION DEFINITIONS ------------------------

static inline void ranging_response(){

    /* Receive UWB poll msg */
        sit_receive_now(34464, 34464);

        msg_simple_t rx_poll_msg;

        /* 1) Check poll explicitly */
        if (!sit_check_msg_id(INITIATOR_INIT_MSG, &rx_poll_msg)) {
            LOG_WRN("Poll not received");
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
            return;
        }

        // If the the msg was not meant for this node return from the function call and wait for a new msg 
        if(rx_poll_msg.header.dest != responder_id) return;

        /* 2) compute resp tx time safely */
        uint64_t poll_rx_ts = get_rx_timestamp_u64();
        uint64_t resp_tx_ts_dwt = poll_rx_ts + (uint64_t)POLL_RX_TO_RESP_TX_DLY_UUS_T * (uint64_t)UUS_TO_DWT_TIME;
        uint32_t resp_tx_time = (uint32_t)(resp_tx_ts_dwt >> 8);

        /* 3) prepare response */
        msg_simple_t msg_ds_poll_resp = {
                RESPONDER_RESP_MSG, // msg id => it is the second msg
                rx_poll_msg.header.sequence,
                rx_poll_msg.header.dest,
                rx_poll_msg.header.source,
                0
            };

        sit_set_rx_after_tx_delay(RESP_TX_TO_FINAL_RX_DLY_UUS_T);
        sit_set_rx_timeout(FINAL_RX_TIMEOUT_T);
        sit_set_preamble_detection_timeout(PRE_TIMEOUT);

        /* 4) send */
        if (!sit_send_at_with_response((uint8_t*)&msg_ds_poll_resp, sizeof(msg_simple_t), resp_tx_time)) {
            LOG_WRN("Failed to send response");
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
            return;
        }

        /* 5) check final explicitly */
        msg_ds_twr_final_t rx_ds_final_msg;
        if (!sit_check_ds_final_msg_id(INITIATOR_FIN_MESS_MSG, &rx_ds_final_msg)) {
            LOG_WRN("Final not received");
            dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
            return;
        }

        /* proceed to timestamp extraction & distance calculation... */


    
        // Calculates the distance 
        uint64_t resp_tx_ts = get_tx_timestamp_u64();
        uint64_t final_rx_ts = get_rx_timestamp_u64();

        uint32_t poll_tx_ts = rx_ds_final_msg.poll_tx_ts;
        uint32_t resp_rx_ts = rx_ds_final_msg.resp_rx_ts;
        uint32_t final_tx_ts = rx_ds_final_msg.final_tx_ts;

        uint32_t poll_rx_ts_32, resp_tx_ts_32, final_rx_ts_32;
        poll_rx_ts_32 = (uint32_t) poll_rx_ts;
        resp_tx_ts_32 = (uint32_t) resp_tx_ts;
        final_rx_ts_32 = (uint32_t) final_rx_ts;

        double Ra, Rb, Da, Db;
        uint32_t tof_dtu;
        Ra = (double)(resp_rx_ts - poll_tx_ts);
        Rb = (double)(final_rx_ts_32 - resp_tx_ts_32);
        Da = (double)(final_tx_ts - resp_rx_ts);
        Db = (double)(resp_tx_ts_32 - poll_rx_ts_32);
        tof_dtu = abs((uint32_t)((Ra * Rb - Da * Db) / (Ra + Rb + Da + Db)));

        
        
        double tof = tof_dtu * DWT_TIME_UNITS;
        double distance = tof * SPEED_OF_LIGHT;
        LOG_INF("tof_dtu : %u", tof_dtu);
        LOG_INF("Distance: %lf", distance);
        double scale_factor = DWT_TIME_UNITS * SPEED_OF_LIGHT;
        LOG_INF("Scale Factor: %e", scale_factor);
        
        uint64_t fin_time = get_rx_timestamp_u64();
        uint64_t fin_time_dwt = fin_time + (uint64_t)POLL_RX_TO_RESP_TX_DLY_UUS_T * (uint64_t)UUS_TO_DWT_TIME;
        uint32_t fin_time_tmsp = (uint32_t)(fin_time_dwt >> 8);


        // Prepare message
        tof_dtu_msg measurment_msg = {
            .msg_id      = 0xA4,       // Unique message ID for JSON
            .sequence    = RESPONDER_DATA_MSG,          // Sequence index
            .tof_dtu = tof_dtu         // Raw ToF value
        };

        // Send immediately (no delayed TX required here)
        if (!sit_send_at((uint8_t *)&measurment_msg, sizeof(tof_dtu_msg), fin_time_tmsp)) {
            LOG_WRN("Failed to send JSON distance message");
            return;
        }


		frame_sequenz++;

}


// ------------------------ MAIN ------------------------


int main(void) {
	printk(APP_NAME);
	printk("==================\n");

    // INIT LED and let them Blink one Time to see Intitalion Finshed
    sit_led_init();

	int init_ok = 0;
    do {
		init_ok = sit_init();
	} while (init_ok > 1);

    if(init_ok < 0){
        sit_set_led(2, 1);
    } else {
        sit_set_led(1, 1);
    }


    printk("2==================\n");

    LOG_INF("LED setup completed");

    while(1){

        ranging_response();
        k_sleep(K_MSEC(5));

    }

    return 0;
}