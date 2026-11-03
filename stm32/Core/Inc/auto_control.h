#ifndef AUTO_CONTROL_H
#define AUTO_CONTROL_H

#include <stdint.h>

#define AUTO_STATE_IDLE       0U
#define AUTO_STATE_WAIT_PI    1U
#define AUTO_STATE_PROBE      2U
#define AUTO_STATE_DUAL       3U
#define AUTO_STATE_TRACK      4U
#define AUTO_STATE_LOCKED     5U
#define AUTO_STATE_ERROR      6U

#define AUTO_TARGET_DIAGONAL  1U
#define AUTO_TARGET_CIRCLE    2U
#define AUTO_TARGET_EIGHT     3U

void Auto_Control_Init(void);
void Auto_Control_Poll(void);
void Auto_Control_EnterPage(void);
void Auto_Control_LeavePage(void);
void Auto_Control_StartTarget(uint8_t target);
uint8_t Auto_Control_IsBusy(void);
uint8_t Auto_Control_IsPiOnline(void);

#endif
