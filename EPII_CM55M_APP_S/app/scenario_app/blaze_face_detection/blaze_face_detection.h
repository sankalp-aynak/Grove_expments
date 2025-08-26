/*
 * tflm_fd_fm.h
 *
 *  Created on: Feb 15, 2023
 *      Author: bigcat-himax
 */

#pragma once

#define APP_BLOCK_FUNC() do{ \
	__asm volatile("b    .");\
	}while(0)

int app_main(void);
void SetPSPDNoVid();