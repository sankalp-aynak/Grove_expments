/*
 * cisdp_cfg.h
 *
 *  Created on: 20240122
 *      Author: 901912
 *
 *      HW5X5
 *      RGB: R = W*H byte, G = W*H byte, B = W*H byte
 *      YUV422: Y= W*H byte, U = ((W*H)>>1) byte, V = ((W*H)>>1) byte
 *      YUV420: Y= W*H byte, U = ((W*H)>>2) byte, V = ((W*H)>>2) byte
 *
 *      JPEG
 *      RAW8(YUV400) x4 Compress = ((613+ (W/16)*(H/16)* 64 + 35) >>2 ) <<2 byte
 *      RAW8(YUV400) x10 Compress = ((613+ (W/16)*(H/16)* 24 + 35) >>2 ) <<2 byte
 *      YUV422 x4 Compress = ((623+ (W/16)*(H/16)* 128 + 35) >>2 ) <<2 byte
 *      YUV422 x10 Compress = ((623+ (W/16)*(H/16)* 50 + 35) >>2 ) <<2  byte
 *      YUV420 x4 Compress = ((623+ (W/16)*(H/16)* 96 + 35) >>2 ) <<2  byte
 *      YUV420 x10 Compress = ((623+ (W/16)*(H/16)* 38 + 35) >>2 ) <<2  byte
 *
 *      CDM
 *      Hot Pixel No Pack + No Meta Data: High= W*H byte, Low= W*H byte, Hot Pixel = W*H byte
 *      Hot Pixel Pack + No Meta Data: High= W*H byte, Low= W*H byte, Hot Pixel = W*H/8 byte
 *      Hot Pixel No Pack + Meta Data: High= W*H byte, Low= W*H byte, Hot Pixel = W*H+3*4+H+W+(H<<1) byte
 *      Hot Pixel Pack + Meta Data: High= W*H byte, Low= W*H byte, Hot Pixel = (W*H>>3)+3*4+H+W+(H<<1) byte
 */

#ifndef APP_SCENARIO_CISDP_CFG_H_
#define APP_SCENARIO_CISDP_CFG_H_

#include "hx_drv_gpio.h"
#include "hx_drv_inp.h"

#define USE_RAW8 0

#define OV5647_SENSOR_I2CID			(0x10)
#define OV5647_MIPI_CLOCK_FEQ		(402) //MHz
#define OV5647_MIPI_LANE_CNT		(2)
#if USE_RAW8
#define OV5647_MIPI_DPP				(8) //depth per pixel
#else
#define OV5647_MIPI_DPP				(10) //depth per pixel
#endif
#define OV5647_MIPITX_CNTCLK_EN		(1)  //continuous clock output enable
#define SENSORDPLIB_SENSOR_OV5647	(SENSORDPLIB_SENSOR_HM2130)
#define DYNAMIC_ADDRESS

#define OV5647_SENSOR_WIDTH			560
#define OV5647_SENSOR_HEIGHT 		672
#define OV5647_INP_CROP_WIDTH   	OV5647_SENSOR_WIDTH
#define OV5647_INP_CROP_HEIGHT  	OV5647_SENSOR_HEIGHT
#define OV5647_INP_OUT_WIDTH		OV5647_SENSOR_WIDTH
#define OV5647_INP_OUT_HEIGHT		OV5647_SENSOR_HEIGHT
#define OV5647_HW2x2_CROP_WIDTH		OV5647_SENSOR_WIDTH
#define OV5647_HW2x2_CROP_HEIGHT	OV5647_SENSOR_HEIGHT
#define OV5647_HW5x5_CROP_WIDTH		OV5647_SENSOR_WIDTH
#define OV5647_HW5x5_CROP_HEIGHT	OV5647_SENSOR_HEIGHT

#ifdef TRUSTZONE_SEC
#define EXT_RAM_START   BASE_ADDR_SRAM0_ALIAS
#define MAX_SRAM_ADDR	(BASE_ADDR_SRAM1_ALIAS+1024*1024-1)
#else
#ifndef TRUSTZONE
#define EXT_RAM_START   BASE_ADDR_SRAM0_ALIAS
#define MAX_SRAM_ADDR	(BASE_ADDR_SRAM1_ALIAS+1024*10242-1)
#else
#define EXT_RAM_START   BASE_ADDR_SRAM0
#define MAX_SRAM_ADDR	(BASE_ADDR_SRAM1+1024*1024-1)
#endif
#endif

#define CIS_MIRROR_SETTING			(0x00) //0x00: off/0x01:H-Mirror/0x02:V-Mirror/0x03:HV-Mirror
#define CIS_I2C_ID					OV5647_SENSOR_I2CID
#define CIS_MIPI_LANE_NUMBER		(0x02)
#define DEAULT_XHSUTDOWN_PIN		AON_GPIO2


/*
 * DP SENCTRL CFG
 */
#define SENCTRL_SENSOR_TYPE			SENSORDPLIB_SENSOR_OV5647
#define SENCTRL_STREAM_TYPE			SENSORDPLIB_STREAM_NONEAOS
#define SENCTRL_SENSOR_WIDTH 		OV5647_SENSOR_WIDTH
#define SENCTRL_SENSOR_HEIGHT 		OV5647_SENSOR_HEIGHT
#define SENCTRL_SENSOR_CH	 		1

/*
 * DP INP CFG
 *
 * SENSOR --> INP_CROP --> INP_BINNING --> INP_SUBSAMPLE
 *
 * CROP DISABLE: DP_INP_CROP_START_X/DP_INP_CROP_START_Y/DP_INP_CROP_WIDTH/DP_INP_CROP_HEIGHT all 0
 */
#define DP_INP_CASE					1
#define DP_INP_SUBSAMPLE			INP_SUBSAMPLE_DISABLE
#define DP_INP_BINNING				INP_BINNING_DISABLE
#define DP_INP_CROP_START_X			0
#define DP_INP_CROP_START_Y			0
#define DP_INP_OUT_WIDTH 		    SENCTRL_SENSOR_WIDTH
#define DP_INP_OUT_HEIGHT 		    SENCTRL_SENSOR_HEIGHT
#define DP_INP_1X_SUBSAMPLE			INP_SUBSAMPLE_DISABLE
#define DP_INP_1X_OUT_WIDTH 	    OV5647_SENSOR_WIDTH
#define DP_INP_1X_OUT_HEIGHT	    OV5647_SENSOR_HEIGHT

#endif /* APP_SCENARIO_CISDP_CFG_H_ */