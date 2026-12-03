#ifndef CAN_DATA_H
#define CAN_DATA_H

#include <stdint.h>

enum class CAN_MsgType {
    brake_pedal,
    one_pedal,
    throttle,
};

typedef struct {
    float time;
    CAN_MsgType msgType;
    float data;
} CAN_Data;

const CAN_Data data_Test_case_01[8][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 5.95663}, {0.00000, CAN_MsgType::throttle, 1.91836}, {0.00000, CAN_MsgType::one_pedal, 79.00000}, },
    { {0.99000, CAN_MsgType::brake_pedal, 5.95663}, {0.99000, CAN_MsgType::throttle, 1.91836}, {0.99000, CAN_MsgType::one_pedal, 79.00000}, },
    { {1.00000, CAN_MsgType::brake_pedal, -1.00000}, {1.00000, CAN_MsgType::throttle, 0.00000}, {1.00000, CAN_MsgType::one_pedal, 0.00000}, },
    { {1.01000, CAN_MsgType::brake_pedal, 101.00000}, {1.01000, CAN_MsgType::throttle, 0.00000}, {1.01000, CAN_MsgType::one_pedal, 0.00000}, },
    { {1.02000, CAN_MsgType::brake_pedal, 0.00000}, {1.02000, CAN_MsgType::throttle, -1.00000}, {1.02000, CAN_MsgType::one_pedal, 0.00000}, },
    { {1.03000, CAN_MsgType::brake_pedal, 0.00000}, {1.03000, CAN_MsgType::throttle, 101.00000}, {1.03000, CAN_MsgType::one_pedal, 0.00000}, },
    { {1.04000, CAN_MsgType::brake_pedal, 0.00000}, {1.04000, CAN_MsgType::throttle, 0.00000}, {1.04000, CAN_MsgType::one_pedal, 1.00000}, },
    { {1.05000, CAN_MsgType::brake_pedal, 0.00000}, {1.05000, CAN_MsgType::throttle, 30.00000}, {1.05000, CAN_MsgType::one_pedal, 1.00000}, },
};

const CAN_Data data_Test_case_02[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, -3.47559}, {0.00000, CAN_MsgType::throttle, 2.60941}, {0.00000, CAN_MsgType::one_pedal, -7.00000}, },
};

const CAN_Data data_Test_case_03[4][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 0.00000}, {0.00000, CAN_MsgType::throttle, 0.00000}, {0.00000, CAN_MsgType::one_pedal, 0.00000}, },
    { {0.01000, CAN_MsgType::brake_pedal, 100.00000}, {0.01000, CAN_MsgType::throttle, 0.00000}, {0.01000, CAN_MsgType::one_pedal, 0.00000}, },
    { {0.02000, CAN_MsgType::brake_pedal, 0.00000}, {0.02000, CAN_MsgType::throttle, 0.00000}, {0.02000, CAN_MsgType::one_pedal, 1.00000}, },
    { {0.03000, CAN_MsgType::brake_pedal, 101.00000}, {0.03000, CAN_MsgType::throttle, 0.00000}, {0.03000, CAN_MsgType::one_pedal, 0.00000}, },
};

const CAN_Data data_Test_case_04[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 0.00000}, {0.00000, CAN_MsgType::throttle, -1.00000}, {0.00000, CAN_MsgType::one_pedal, 2.00000}, },
};

const CAN_Data data_Test_case_05[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 0.00000}, {0.00000, CAN_MsgType::throttle, 101.00000}, {0.00000, CAN_MsgType::one_pedal, 2.00000}, },
};

const CAN_Data data_Test_case_06[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 100.00000}, {0.00000, CAN_MsgType::throttle, -1.00000}, {0.00000, CAN_MsgType::one_pedal, 2.00000}, },
};

const CAN_Data data_Test_case_07[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 100.00000}, {0.00000, CAN_MsgType::throttle, 101.00000}, {0.00000, CAN_MsgType::one_pedal, 2.00000}, },
};

const CAN_Data data_Test_case_08[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 0.00000}, {0.00000, CAN_MsgType::throttle, -1.00000}, {0.00000, CAN_MsgType::one_pedal, 1.00000}, },
};

const CAN_Data data_Test_case_09[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 0.00000}, {0.00000, CAN_MsgType::throttle, 101.00000}, {0.00000, CAN_MsgType::one_pedal, 1.00000}, },
};

const CAN_Data data_Test_case_10[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 0.00000}, {0.00000, CAN_MsgType::throttle, 0.00000}, {0.00000, CAN_MsgType::one_pedal, -2.00000}, },
};

const CAN_Data data_Test_case_11[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 0.00000}, {0.00000, CAN_MsgType::throttle, 30.00000}, {0.00000, CAN_MsgType::one_pedal, 1.00000}, },
};

const CAN_Data data_Test_case_12[1][3] = {
    { {0.00000, CAN_MsgType::brake_pedal, 100.00000}, {0.00000, CAN_MsgType::throttle, 0.00000}, {0.00000, CAN_MsgType::one_pedal, 1.00000}, },
};

// Helper macros for cycling through data arrays
#define NUM_ROWS(arr)  (sizeof(arr) / sizeof((arr)[0]))
#define NUM_COLS(arr)  (sizeof((arr)[0]) / sizeof((arr)[0][0]))



#endif // CAN_DATA_H
