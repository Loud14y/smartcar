//
// Created by 52646 on 2026/11/20.
//

#ifndef ARM_H
#define ARM_H

#include "proto.h"

void arm_init(void);
void arm_update(const rc_frame_t *f);
void arm_home(void);
void arm_set_slow(uint8_t on);

#endif /* ARM_H */
