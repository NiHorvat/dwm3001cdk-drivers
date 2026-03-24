#ifndef MY_DATA_STRUCT_H
#define MY_DATA_STRUCT_H

#include <stdint.h>


typedef struct {
    uint32_t msg_id;
    uint32_t sequence;
    uint32_t tof_dtu;
    uint32_t fill;
} tof_dtu_msg;

enum{

    INITIATOR_INIT_MSG = 0,
    RESPONDER_RESP_MSG = 2,
    INITIATOR_FIN_MESS_MSG = 3,
    RESPONDER_DATA_MSG = 4,

};


#endif //MY_DATA_STRUCT_H
