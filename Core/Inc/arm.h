//
// Created by 52646 on 2026/11/20.
//

#ifndef ARM_H
#define ARM_H

#include "proto.h"

void arm_init(void);
void arm_update(const rc_frame_t *f);
void arm_set_slow(uint8_t on);
void arm_safe(void);                     /* 失联/急停/刹车时把云台停转 */
void arm_set_pan_stop(uint16_t us);      /* 现场微调云台零点 */
uint16_t arm_pan_stop(void);

#endif /* ARM_H */
