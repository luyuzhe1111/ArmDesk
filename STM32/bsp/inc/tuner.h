#ifndef GX_TUNER_H
#define GX_TUNER_H
#include <stdbool.h>
#include <stdint.h>
/* UART5 PC12 TX, PD2 RX (radar connector). Match the radio's TTL rate. */
#define TUNER_BAUD 115200U
#define TUNER_DEAD_MS 600U

typedef struct {
    float kp,kd,speed,accel,smooth;
    uint8_t color,tol,frames;
} TuneVision;
extern TuneVision tune_v;
extern uint8_t tune_axis, tune_blocks;
void Tune_Task(bool cam_ok,bool car_ok);
bool Tune_Service(void);
bool Tune_Wait(uint32_t ms);
void Tune_RadioError(void);
void Tune_RadioSent(void);
void Tune_Position(uint8_t id,int64_t count);
void Tune_CancelPWM(void);
bool Tune_Axis(uint8_t id,char op,int32_t pulse,uint16_t rpm,uint8_t acc);
bool Tune_Servo(uint8_t id,int32_t angle10,uint16_t ms);
bool Tune_Calibrated(void);
bool Tune_VerifyLower(uint8_t id,int64_t count);
bool Tune_ZeroSpeed(void);
bool Tune_CheckBase(void);
bool Tune_Drive(int32_t dir,int32_t speed,int32_t ms);
#endif
