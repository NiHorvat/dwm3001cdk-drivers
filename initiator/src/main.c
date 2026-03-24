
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

/* Example application name */
#define LOG_DISTANCE(tag_id, anchor_id, distance) \
                        printk("$DATA$ [{\"TAG_ID\": %d, \"ANCHOR_ID\": %d, \"DISTANCE_MEASURED\": %f},]\n", \
                            tag_id, anchor_id, distance);


#define APP_NAME "SIMPLE DS-TWR Initiator EXAMPLE\n"

/* Inter-ranging delay period, in milliseconds. */
#define RNG_DELAY_MS 1000

/* Default antenna delay values for 64 MHz PRF. See NOTE 2 below. */
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

/* Indexes to access some of the fields in the frames defined above. */
#define ALL_MSG_SN_IDX          2
#define RESP_MSG_POLL_RX_TS_IDX 10
#define RESP_MSG_RESP_TX_TS_IDX 14
#define RESP_MSG_TS_LEN         4
/* Frame sequence number, incremented after each transmission. */

#define CPU_PROCESSING_TIME 400
#define POLL_TX_TO_RESP_RX_DLY_UUS_T (350 + CPU_PROCESSING_TIME)
#define RESP_RX_TO_FINAL_TX_DLY_UUS_T (350 + CPU_PROCESSING_TIME)
#define RESP_RX_TIMEOUT_UUS_T 1150
#define PRE_TIMEOUT 5

#define ANCHORS_COUNT 4


// ------------------------ GOOFY DEFINES ------------------------

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define LOG_DISTANCE(tag_id, anchor_id, distance) \
                        printk("$DATA$ [{\"TAG_ID\": %d, \"ANCHOR_ID\": %d, \"DISTANCE_MEASURED\": %f},]\n", \
                            tag_id, anchor_id, distance);


// ------------------------ FUNCTION DECLARATIONS ------------------------

static inline void rangefind_to_anchor_id(int anchor_id);

static inline void log_distances();


// ------------------------ GLOBAL VARIABLES ------------------------

uint8_t this_initiator_node_id  = 1;

uint8_t anhor_node_ids[] = {2,3,4, 5};

uint8_t frame_sequenz = 0;

double distances_measured[ANCHORS_COUNT] = {0};



// ------------------------ FUNCTION DEFINITIONS ------------------------

static inline void log_distances(int most_recent_anchor_index){

    int most_recent_anchor = anhor_node_ids[most_recent_anchor_index];
    printk("$DATA$ {MRA : %d, [",most_recent_anchor);
    for(int i = 0; i < ANCHORS_COUNT; i++){
        printk("{\"TAG_ID\": %d, \"ANCHOR_ID\": %d, \"DISTANCE_MEASURED\": %f},", this_initiator_node_id,anhor_node_ids[i], distances_measured[i]);
    }

    printk("]}");

}



static inline void rangefind_to_anchor_id(int anchor_index){


    sit_set_rx_tx_delay_and_rx_timeout(POLL_TX_TO_RESP_RX_DLY_UUS_T, RESP_RX_TIMEOUT_UUS_T);
    sit_set_preamble_detection_timeout(PRE_TIMEOUT);

    // This is where I would loop over responder_node_id all the anchor id,s and send a msg to them
    // I would not calculate nothing here and would send it all using UART to my raspberry pie 
    // on whom I would do the trilateration alg
    msg_simple_t twr_poll = {twr_1_poll, frame_sequenz, this_initiator_node_id , anhor_node_ids[anchor_index],INITIATOR_INIT_MSG};
    sit_start_poll((uint8_t*) &twr_poll, (uint16_t)sizeof(twr_poll));

    msg_simple_t rx_resp_msg;

    int ret = (int) sit_check_msg_id(RESPONDER_RESP_MSG, &rx_resp_msg);
    if(ret == false){
        LOG_WRN("Something is wrong with Receiving Msg");
        dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        return;
    }
    uint64_t poll_tx_ts = get_tx_timestamp_u64();
    uint64_t resp_rx_ts = get_rx_timestamp_u64();
    
    uint32_t final_tx_time = (resp_rx_ts + (RESP_RX_TO_FINAL_TX_DLY_UUS_T * UUS_TO_DWT_TIME)) >> 8;
    uint64_t final_tx_ts = (((uint64_t)(final_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

    msg_ds_twr_final_t final_msg = {
        INITIATOR_FIN_MESS_MSG,
        rx_resp_msg.header.sequence,
        rx_resp_msg.header.dest,
        rx_resp_msg.header.source,
        (uint32_t)poll_tx_ts,
        (uint32_t)resp_rx_ts,
        (uint32_t)final_tx_ts,
        0
    };

    ret = sit_send_at_with_response((uint8_t*)&final_msg, sizeof(msg_ds_twr_final_t),final_tx_time);    
    if (ret == false) {
        LOG_WRN("Something is wrong with Sending Final Msg");
        dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        return;
    }

    tof_dtu_msg rx_dot_tfu;
    ret = sit_check_msg((uint8_t *)&rx_dot_tfu, sizeof(rx_dot_tfu));
    if(ret == false || rx_dot_tfu.msg_id != 0xA4){
        LOG_WRN("Something wrong with receiving a msg");
        dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        return;
    }

    uint32_t tof_dtu = rx_dot_tfu.tof_dtu;
    double tof = tof_dtu * DWT_TIME_UNITS;
    double distance = tof * SPEED_OF_LIGHT;

    //LOG_DISTANCE(this_initiator_node_id, anchor_id, distance)
    distances_measured[anchor_index] = distance;

    frame_sequenz++;
}


// ------------------------ MAIN ------------------------


int main(void) {
	printk(APP_NAME);
	printk("==================\n");
    
    // INIT LED and let them Blink one Time to see Intitalion Finshed
    sit_led_init();
    int ret;

	ret = sit_init();
    
    if(ret < 0){
        sit_set_led(2, 0);
    } else {
        sit_set_led(1, 0);
    }

    /*
        When i get more anchor i will add a for loop to loop over all the anchors
    */
    while(1){
        // Loop through the responder node;
        for(int i = 0; i < ANCHORS_COUNT; i++){
            rangefind_to_anchor_id(i);
            k_sleep(K_MSEC(50));
            log_distances(i);
        }

        k_sleep(K_MSEC(100));

    }
 
    return 0;
}
