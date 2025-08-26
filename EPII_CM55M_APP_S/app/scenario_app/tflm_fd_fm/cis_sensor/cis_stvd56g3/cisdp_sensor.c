/*
 * cisdp_sensor.c
 *
 *  Created on: 20240122
 *      Author: 901912
 */

#include "cisdp_sensor.h"
#include "cisdp_cfg.h"
#include "hx_drv_CIS_common.h"
#include "hx_drv_timer.h"
#include "hx_drv_hxautoi2c_mst.h"
#include "hx_drv_CIS_common.h"

#include "WE2_core.h"
#include "WE2_debug.h"
#include "hx_drv_swreg_aon.h"
#include "hx_drv_scu_export.h"
#include "driver_interface.h"
#include "hx_drv_scu.h"
#include "math.h"
#include "memory_manage.h"

#include "common_config.h"

#define GROVE_VISION_AI

#ifdef TRUSTZONE_SEC
#ifdef IP_INST_NS_csirx
#define	CSIRX_REGS_BASE 				BASE_ADDR_MIPI_RX_CTRL
#define CSIRX_DPHY_REG					(BASE_ADDR_APB_MIPI_RX_PHY+0x50)
#define CSIRX_DPHY_TUNCATE_REG			(BASE_ADDR_APB_MIPI_RX_PHY+0x48)
#else
#define CSIRX_REGS_BASE             	BASE_ADDR_MIPI_RX_CTRL_ALIAS
#define CSIRX_DPHY_REG					(BASE_ADDR_APB_MIPI_RX_PHY_ALIAS+0x50)
#define CSIRX_DPHY_TUNCATE_REG			(BASE_ADDR_APB_MIPI_RX_PHY_ALIAS+0x48)
#endif
#else
#ifndef TRUSTZONE
#define CSIRX_REGS_BASE             	BASE_ADDR_MIPI_RX_CTRL_ALIAS
#define CSIRX_DPHY_REG					(BASE_ADDR_APB_MIPI_RX_PHY_ALIAS+0x50)
#define CSIRX_DPHY_TUNCATE_REG			(BASE_ADDR_APB_MIPI_RX_PHY_ALIAS+0x48)
#else
#define CSIRX_REGS_BASE             	BASE_ADDR_MIPI_RX_CTRL
#define CSIRX_DPHY_REG					(BASE_ADDR_APB_MIPI_RX_PHY+0x50)
#define CSIRX_DPHY_TUNCATE_REG			(BASE_ADDR_APB_MIPI_RX_PHY+0x48)
#endif
#endif

static volatile uint32_t g_wdma1_baseaddr;
static volatile uint32_t g_wdma2_baseaddr;
static volatile uint32_t g_wdma3_baseaddr;
static volatile uint32_t g_jpegautofill_addr;

#define VD56G3_REG_SYSTEM_FSM 0x028
#define VD56G3_REG_ERROR_CODE 0x01C
#define STATE_READY_TO_BOOT 1
#define STATE_SW_STANDBY 2
#define STATE_STREAMING 3

#define DISABLE_STOPPING_STREAM

#if USE_RAW8
static HX_CIS_SensorSetting_t STVD56G3_init_setting[] = {
#include "STVD56G3_mipi_2lane_raw8.i"
};
#else
static HX_CIS_SensorSetting_t STVD56G3_init_setting[] = {
#include "STVD56G3_mipi_2lane.i"
};
#endif

//Sankalp
void check_sensor_register(uint16_t target_addr) {
    uint8_t reg_val = 0;
    HX_CIS_ERROR_E result;
    result = hx_drv_cis_get_reg(target_addr, &reg_val);
    if (result == HX_CIS_NO_ERROR) {
        dbg_printf(DBG_LESS_INFO, "Register [0x%04X] = 0x%02X\n", target_addr, reg_val);
    }
    else {
        dbg_printf(DBG_LESS_INFO, "Read failed at [0x%04X], error = %d\n", target_addr, result);
    }
}
 
// //Sankalp
void set_sensor_register(uint16_t target_addr, uint8_t reg_val) {
    HX_CIS_ERROR_E result;
    result = hx_drv_cis_set_reg(target_addr, reg_val, 0);
    if (result == HX_CIS_NO_ERROR) {
        dbg_printf(DBG_LESS_INFO, "Register [0x%04X] set to 0x%02X\n", target_addr, reg_val);
    }
    else {
        dbg_printf(DBG_LESS_INFO, "Write failed at [0x%04X], error = %d\n", target_addr, result);
    }
}
 
//Sankalp GPIO0 GPIO_out debug for oscilloscope
void pulse_gpio0_debug() {
    hx_drv_cis_set_reg(0x0467, 0x15, 0); // Set HIGH
    hx_drv_timer_cm55x_delay_ms(1, TIMER_STATE_DC);    // Check if this is actually delays                
    hx_drv_cis_set_reg(0x0467, 0x05, 0); // Set LOW
}

static void cisdp_wdma_addr_init()
{
	g_jpegautofill_addr = mm_reserve_align(100, 0x20);

	size_t wdma1_size = OV5647_SENSOR_WIDTH * OV5647_SENSOR_HEIGHT * OV5647_MIPI_DPP / 8;
	g_wdma1_baseaddr = mm_reserve(wdma1_size);
	if(g_wdma1_baseaddr != 0)
		g_wdma2_baseaddr = g_wdma1_baseaddr;
	else
		return;

	g_wdma3_baseaddr = mm_reserve(wdma1_size);
    sensordplib_set_xDMA_baseaddrbyapp(g_wdma1_baseaddr, g_wdma2_baseaddr, g_wdma3_baseaddr);
	sensordplib_set_jpegfilesize_addrbyapp(g_jpegautofill_addr);

	xprintf("WD1[%x], WD2_J[%x], WD3_RAW[%x], JPEG[%x]\n",g_wdma1_baseaddr, g_wdma2_baseaddr, g_wdma3_baseaddr, g_jpegautofill_addr);
}

void set_dp_pll()
{
	SCU_PDHSC_DPCLK_CFG_T cfg;
	hx_drv_scu_get_pdhsc_dpclk_cfg(&cfg);

	cfg.mipiclk.hscmipiclksrc = SCU_HSCMIPICLKSRC_PLL;
	cfg.mipiclk.hscmipiclkdiv = 0;

	hx_drv_scu_set_pdhsc_dpclk_cfg(cfg, 1, 1);

	uint32_t mipi_pixel_clk;
	hx_drv_scu_get_freq(SCU_CLK_FREQ_TYPE_HSC_MIPI_RXCLK, &mipi_pixel_clk);
	mipi_pixel_clk = mipi_pixel_clk / 1000000;

	dbg_printf(DBG_LESS_INFO, "MIPI TX CLK: %dM\n", mipi_pixel_clk);
}

void set_mipi_csirx_enable()
{
	uint32_t bitrate_1lane = OV5647_MIPI_CLOCK_FEQ*2;
	uint32_t mipi_lnno = OV5647_MIPI_LANE_CNT;
	uint32_t pixel_dpp = OV5647_MIPI_DPP;
	uint32_t line_length = OV5647_SENSOR_WIDTH;
	uint32_t frame_length = OV5647_SENSOR_HEIGHT;
	uint32_t byte_clk = bitrate_1lane/8;
	uint32_t continuousout = OV5647_MIPITX_CNTCLK_EN;
	uint32_t deskew_en = 0;
	uint32_t mipi_pixel_clk;

	set_dp_pll();

	hx_drv_scu_get_freq(SCU_CLK_FREQ_TYPE_HSC_MIPI_RXCLK, &mipi_pixel_clk);
	mipi_pixel_clk = mipi_pixel_clk / 1000000;

	dbg_printf(DBG_LESS_INFO, "MIPI CSI Init Enable\n");
	dbg_printf(DBG_LESS_INFO, "MIPI TX CLK: %dM\n", mipi_pixel_clk);
	dbg_printf(DBG_LESS_INFO, "MIPI BITRATE 1LANE: %dM\n", bitrate_1lane);
	dbg_printf(DBG_LESS_INFO, "MIPI DATA LANE: %d\n", mipi_lnno);
	dbg_printf(DBG_LESS_INFO, "MIPI PIXEL DEPTH: %d\n", pixel_dpp);
	dbg_printf(DBG_LESS_INFO, "MIPI LINE LENGTH: %d\n", line_length);
	dbg_printf(DBG_LESS_INFO, "MIPI FRAME LENGTH: %d\n", frame_length);
	dbg_printf(DBG_LESS_INFO, "MIPI CONTINUOUSOUT: %d\n", continuousout);
	dbg_printf(DBG_LESS_INFO, "MIPI DESKEW: %d\n", deskew_en);

	uint32_t n_preload = 15;
	uint32_t l_header = 4;
	uint32_t l_footer = 2;

	double t_input = (double)(l_header+line_length*pixel_dpp/8+l_footer)/(mipi_lnno*byte_clk)+0.06;
	double t_output = (double)line_length/mipi_pixel_clk;
	double t_preload = (double)(7+(n_preload*4)/mipi_lnno)/mipi_pixel_clk;

	double delta_t = t_input - t_output - t_preload;

	dbg_printf(DBG_LESS_INFO, "t_input: %dns\n", (uint32_t)(t_input*1000));
	dbg_printf(DBG_LESS_INFO, "t_output: %dns\n", (uint32_t)(t_output*1000));
	dbg_printf(DBG_LESS_INFO, "t_preload: %dns\n", (uint32_t)(t_preload*1000));

	uint16_t rx_fifo_fill = 0;
	uint16_t tx_fifo_fill = 0;

	if(delta_t <= 0)
	{
		delta_t = 0 - delta_t;
		tx_fifo_fill = ceil(delta_t*byte_clk*mipi_lnno/4/(pixel_dpp/2))*(pixel_dpp/2);
		rx_fifo_fill = 0;
	}
	else
	{
		rx_fifo_fill = ceil(delta_t*byte_clk*mipi_lnno/4/(pixel_dpp/2))*(pixel_dpp/2);
		tx_fifo_fill = 0;
	}
	dbg_printf(DBG_LESS_INFO, "MIPI RX FIFO FILL: %d\n", rx_fifo_fill);
	dbg_printf(DBG_LESS_INFO, "MIPI TX FIFO FILL: %d\n", tx_fifo_fill);

	/*
	 * Reset CSI RX/TX
	 */
	dbg_printf(DBG_LESS_INFO, "RESET MIPI CSI RX/TX\n");
	SCU_DP_SWRESET_T dp_swrst;
	drv_interface_get_dp_swreset(&dp_swrst);
	dp_swrst.HSC_MIPIRX = 0;
	dp_swrst.HSC_MIPITX = 0;

	hx_drv_scu_set_DP_SWReset(dp_swrst);
	hx_drv_timer_cm55x_delay_us(50, TIMER_STATE_DC);

	dp_swrst.HSC_MIPIRX = 1;
	dp_swrst.HSC_MIPITX = 1;
	hx_drv_scu_set_DP_SWReset(dp_swrst);

    MIPIRX_DPHYHSCNT_CFG_T hscnt_cfg;
    hscnt_cfg.mipirx_dphy_hscnt_clk_en = 0;
    hscnt_cfg.mipirx_dphy_hscnt_ln0_en = 1;
    hscnt_cfg.mipirx_dphy_hscnt_ln1_en = 1;

    if(mipi_pixel_clk == 200) //pll200
    {
		hscnt_cfg.mipirx_dphy_hscnt_clk_val = 0x03;
		hscnt_cfg.mipirx_dphy_hscnt_ln0_val = 0x10;
		hscnt_cfg.mipirx_dphy_hscnt_ln1_val = 0x10;
    }
    else if(mipi_pixel_clk == 300) //pll300
    {
		hscnt_cfg.mipirx_dphy_hscnt_clk_val = 0x03;
		hscnt_cfg.mipirx_dphy_hscnt_ln0_val = 0x18;
		hscnt_cfg.mipirx_dphy_hscnt_ln1_val = 0x18;
    }
    else //rc96
    {
		hscnt_cfg.mipirx_dphy_hscnt_clk_val = 0x03;
		hscnt_cfg.mipirx_dphy_hscnt_ln0_val = 0x06;
		hscnt_cfg.mipirx_dphy_hscnt_ln1_val = 0x06;
    }
    sensordplib_csirx_set_hscnt(hscnt_cfg);

    if(pixel_dpp == 10 || pixel_dpp == 8)
    {
    	sensordplib_csirx_set_pixel_depth(pixel_dpp);
    }
    else
    {
    	dbg_printf(DBG_LESS_INFO, "PIXEL DEPTH fail %d\n", pixel_dpp);
        return;
    }

	sensordplib_csirx_set_deskew(deskew_en);
	sensordplib_csirx_set_fifo_fill(rx_fifo_fill);
    sensordplib_csirx_enable(mipi_lnno);

    dbg_printf(DBG_LESS_INFO, "VMUTE: 0x%08X\n", *(uint32_t*)(SCU_LSC_ADDR+0x408));
    dbg_printf(DBG_LESS_INFO, "0x53061000: 0x%08X\n", *(uint32_t*)(CSITX_REGS_BASE+0x1000));
    dbg_printf(DBG_LESS_INFO, "0x53061004: 0x%08X\n", *(uint32_t*)(CSITX_REGS_BASE+0x1004));
    dbg_printf(DBG_LESS_INFO, "0x53061008: 0x%08X\n", *(uint32_t*)(CSITX_REGS_BASE+0x1008));
    dbg_printf(DBG_LESS_INFO, "0x5306100C: 0x%08X\n", *(uint32_t*)(CSITX_REGS_BASE+0x100C));
    dbg_printf(DBG_LESS_INFO, "0x53061010: 0x%08X\n", *(uint32_t*)(CSITX_REGS_BASE+0x1010));
}

static void set_mipi_csirx_disable()
{
	dbg_printf(DBG_LESS_INFO, "MIPI CSI Disable\n");

    volatile uint32_t *dphy_reg = (uint32_t *)CSIRX_DPHY_REG;
    volatile uint32_t *csi_static_cfg_reg = (uint32_t *)(CSIRX_REGS_BASE+0x08);
    volatile uint32_t *csi_dphy_lane_control_reg = (uint32_t *)(CSIRX_REGS_BASE+0x40);
    volatile uint32_t *csi_stream0_control_reg = (uint32_t *)(CSIRX_REGS_BASE+0x100);
    volatile uint32_t *csi_stream0_data_cfg = (uint32_t *)(CSIRX_REGS_BASE+0x108);

    sensordplib_csirx_disable();

    dbg_printf(DBG_LESS_INFO, "0x%08X = 0x%08X\n", dphy_reg, *dphy_reg);
    dbg_printf(DBG_LESS_INFO, "0x%08X = 0x%08X\n", csi_static_cfg_reg, *csi_static_cfg_reg);
    dbg_printf(DBG_LESS_INFO, "0x%08X = 0x%08X\n", csi_dphy_lane_control_reg, *csi_dphy_lane_control_reg);
    dbg_printf(DBG_LESS_INFO, "0x%08X = 0x%08X\n", csi_stream0_data_cfg, *csi_stream0_data_cfg);
    dbg_printf(DBG_LESS_INFO, "0x%08X = 0x%08X\n", csi_stream0_control_reg, *csi_stream0_control_reg);
}

static uint8_t read_8bit_register(uint16_t addr)
{
	uint8_t val = 0;
	HX_CIS_ERROR_E result = hx_drv_cis_get_reg(addr, &val);
	if (result != HX_CIS_NO_ERROR)
	{
		dbg_printf(DBG_LESS_INFO, "Error reading register = 0x%02X\n", (uint16_t)(result));
		return 0;
	}

	return val;
}

static uint16_t read_16bit_register(uint16_t addr)
{
	uint8_t val[2];

	uint16_t registerValue = 0;
	for (size_t i = 0; i < 2; ++i)
	{
		HX_CIS_ERROR_E result = hx_drv_cis_get_reg(addr + i, val + i);
		if (result != HX_CIS_NO_ERROR)
		{
			dbg_printf(DBG_LESS_INFO, "Error reading register = 0x%02X\n", (uint16_t)(result));
			return 0;
		}

		registerValue = registerValue | ((uint16_t)(val[i]) << (8 * i));
	}

	return registerValue;
}

static uint32_t read_32bit_register(uint16_t addr)
{
	uint8_t val[4];

	uint32_t registerValue = 0;
	for (size_t i = 0; i < 4; ++i)
	{
		HX_CIS_ERROR_E result = hx_drv_cis_get_reg(addr + i, val + i);
		if (result != HX_CIS_NO_ERROR)
		{
			dbg_printf(DBG_LESS_INFO, "Error reading register = 0x%02X\n", (uint16_t)(result));
			return 0;
		}

		registerValue = registerValue | ((uint32_t)(val[i]) << (8 * i));
	}

	return registerValue;
}

bool set_state_and_poll(uint16_t addr, uint8_t val, uint8_t expectedState)
{
	if (hx_drv_cis_set_reg(addr, val, 0) != HX_CIS_NO_ERROR)
	{
		dbg_printf(DBG_LESS_INFO, "set_state_and_poll error setting register\n");
		return false;
	}

	uint32_t attempts = 0;
	static const uint32_t maxAttempts = 99999999;
	uint8_t readVal = 0;
	do
	{
		uint16_t error_code = read_16bit_register(VD56G3_REG_ERROR_CODE);
		if (error_code != 0)
		{
			dbg_printf(DBG_LESS_INFO, "ERROR_CODE = 0x%X (after %d attempts)\n", error_code, attempts);
			return false;
		}

		if (hx_drv_cis_get_reg(addr, &readVal) != HX_CIS_NO_ERROR)
		{
			dbg_printf(DBG_LESS_INFO, "set_state_and_poll error reading register\n");
			return false;
		}

		if (attempts++ >= maxAttempts)
		{
			break;
		}
	} while (readVal != 0);

	if (attempts == maxAttempts)
	{
		dbg_printf(DBG_LESS_INFO, "set_state_and_poll timed out reading register\n");
		return false;
	}

	attempts = 0;
	uint8_t readState = 0;
	do
	{
		uint16_t error_code = read_16bit_register(VD56G3_REG_ERROR_CODE);
		if (error_code != 0)
		{
			dbg_printf(DBG_LESS_INFO, "ERROR_CODE = 0x%X\n", error_code);
			return false;
		}

		if (hx_drv_cis_get_reg(VD56G3_REG_SYSTEM_FSM, &readState) != HX_CIS_NO_ERROR)
		{
			dbg_printf(DBG_LESS_INFO, "set_state_and_poll error reading FSM register\n");
			return false;
		}

		if (attempts++ >= maxAttempts)
		{
			break;
		}
	} while (readState != expectedState);

	if (attempts == maxAttempts)
	{
		dbg_printf(DBG_LESS_INFO, "set_state_and_poll timed out waiting on status register. Value=%d, Expected=%d\n", 
			(int)(readState),
			(int)(expectedState));
		return false;
	}

	dbg_printf(DBG_LESS_INFO, "set_state_and_poll state is now %d\n", (int)(readState));
	
	return true;
}

int cisdp_sensor_init()
{
    dbg_printf(DBG_LESS_INFO, "cis_VD56G3_init\r\n");

    /*
     * common CIS init
     */
    hx_drv_cis_init((CIS_XHSHUTDOWN_INDEX_E)DEAULT_XHSUTDOWN_PIN, SENSORCTRL_MCLK_DIV3);
    dbg_printf(DBG_LESS_INFO, "mclk DIV3, xshutdown_pin=%d\n" ,DEAULT_XHSUTDOWN_PIN);

	// Enable
    hx_drv_gpio_set_output(AON_GPIO1, GPIO_OUT_HIGH);
    hx_drv_scu_set_PA1_pinmux(SCU_PA1_PINMUX_AON_GPIO1, 1);
	hx_drv_gpio_set_out_value(AON_GPIO1, GPIO_OUT_HIGH);
	dbg_printf(DBG_LESS_INFO, "Set PA1(AON_GPIO1) to High\n");

    hx_drv_cis_set_slaveID(CIS_I2C_ID);
    dbg_printf(DBG_LESS_INFO, "hx_drv_cis_set_slaveID(0x%02X)\n", CIS_I2C_ID);

	uint16_t device_revision = read_16bit_register(0x002);
	dbg_printf(DBG_LESS_INFO, "DEVICE_VERSION = 0x%4X, REVISION = 0x%2X\n", device_revision, device_revision >> 8);

	// Transition from READY_TO_BOOT->SW_STANDBY
	bool boot_success = set_state_and_poll(0x200, 0x1, STATE_SW_STANDBY); 
	if (!boot_success)
	{
		dbg_printf(DBG_LESS_INFO, "VD56G3 failed to transition to boot state\r\n");
		return -1;
	}
	else
	{
		dbg_printf(DBG_LESS_INFO, "VD56G3 successfully transitioned to boot state\r\n");
	}

	dbg_printf(DBG_LESS_INFO, "ERROR_CODE = 0x%X\n", read_16bit_register(VD56G3_REG_ERROR_CODE));

	// Apply all other settings
	if(hx_drv_cis_setRegTable(STVD56G3_init_setting, HX_CIS_SIZE_N(STVD56G3_init_setting, HX_CIS_SensorSetting_t))!= HX_CIS_NO_ERROR)
	{
		dbg_printf(DBG_LESS_INFO, "VD56G3 Init Stream by app fail lalamaala \r\n");
		return -1;
	}
	else
	{
		dbg_printf(DBG_LESS_INFO, "VD56G3 Init Stream by app \n");
	}

	dbg_printf(DBG_LESS_INFO, "ERROR_CODE = 0x%X\n", read_16bit_register(VD56G3_REG_ERROR_CODE));

    return 0;
}

int cisdp_dp_init(bool inp_init, SENSORDPLIB_PATH_E dp_type, evthandlerdp_CBEvent_t cb_event)
{
    cisdp_wdma_addr_init();

 	set_mipi_csirx_enable();

	sensordplib_set_sensorctrl_inp(SENSORDPLIB_SENSOR_HM2130, SENSORDPLIB_STREAM_NONEAOS, SENCTRL_SENSOR_WIDTH, SENCTRL_SENSOR_HEIGHT, INP_SUBSAMPLE_DISABLE);

	HW5x5_CFG_T hw5x5_cfg;
    hw5x5_cfg.hw5x5_path = HW5x5_PATH_BYPASS_5X5;
    hw5x5_cfg.demos_bndmode = DEMOS_BNDODE_REFLECT;
    hw5x5_cfg.demos_color_mode = DEMOS_COLORMODE_YUV400;
    hw5x5_cfg.demos_pattern_mode = DEMOS_PATTENMODE_BGGR;
    hw5x5_cfg.demoslpf_roundmode = DEMOSLPF_ROUNDMODE_FLOOR;
    hw5x5_cfg.hw55_crop_stx = 0;
    hw5x5_cfg.hw55_crop_sty = 0;
    hw5x5_cfg.hw55_in_width = SENCTRL_SENSOR_WIDTH;
    hw5x5_cfg.hw55_in_height = SENCTRL_SENSOR_HEIGHT;

    JPEG_CFG_T jpeg_cfg;
    jpeg_cfg.jpeg_path = JPEG_PATH_ENCODER_EN;
    jpeg_cfg.enc_width = SENCTRL_SENSOR_WIDTH;
    jpeg_cfg.enc_height = SENCTRL_SENSOR_HEIGHT;
    jpeg_cfg.jpeg_enctype = JPEG_ENC_TYPE_YUV400;
    jpeg_cfg.jpeg_encqtable = JPEG_ENC_QTABLE_10X;

	uint8_t cyclic_buffer_cnt = 1;
	sensordplib_set_int_hw5x5_jpeg_wdma23(hw5x5_cfg, jpeg_cfg, cyclic_buffer_cnt, NULL);

	if(cb_event != NULL)
		hx_dplib_evthandler_register_cb(cb_event, SENSORDPLIB_CB_FUNTYPE_DP);

	return 0;
}

void cisdp_sensor_start()
{
	dbg_printf(DBG_LESS_INFO, "ERROR_CODE = 0x%X\n", read_16bit_register(VD56G3_REG_ERROR_CODE));

	bool success = set_state_and_poll(0x201, 0x1, STATE_STREAMING);
	if (!success)
	{
		dbg_printf(DBG_LESS_INFO, "VD56G3 failed to start streaming\r\n");
        return;
	}
	else
	{
		dbg_printf(DBG_LESS_INFO, "VD56G3 started streaming\r\n");
	}

    sensordplib_set_mclkctrl_xsleepctrl_bySCMode();

    sensordplib_set_sensorctrl_start();
	
	dbg_printf(DBG_LESS_INFO, "VD56G3 set_sensorctrl_start done\r\n");

	dbg_printf(DBG_LESS_INFO, "ERROR_CODE = 0x%X\n", read_16bit_register(VD56G3_REG_ERROR_CODE));
	dbg_printf(DBG_LESS_INFO, "SYSTEM_FSM = 0x%X\n", read_8bit_register(VD56G3_REG_SYSTEM_FSM));

	dbg_printf(DBG_LESS_INFO, "EXT_CLOCK = 0x%X\n", read_32bit_register(0x034));
	dbg_printf(DBG_LESS_INFO, "SYSTEM_PLL_CLK = 0x%X\n", read_32bit_register(0x038));
	dbg_printf(DBG_LESS_INFO, "PIXEL_CLK = 0x%X\n", read_32bit_register(0x03C));
	dbg_printf(DBG_LESS_INFO, "MCU_CLK = 0x%X\n", read_32bit_register(0x040));
	dbg_printf(DBG_LESS_INFO, "CLK_SYS_PLL_PREDIV = 0x%X\n", read_8bit_register(0x044));
	dbg_printf(DBG_LESS_INFO, "CLK_SYS_PLL_MULT = 0x%X\n", read_8bit_register(0x045));
	dbg_printf(DBG_LESS_INFO, "CLK_SYS_PLL_OPDIV = 0x%X\n", read_8bit_register(0x046));
	dbg_printf(DBG_LESS_INFO, "CLK_MIPI_PLL_MULT = 0x%X\n", read_8bit_register(0x047));
	dbg_printf(DBG_LESS_INFO, "CLK_MIPI_PLL_OPDIV = 0x%X\n", read_8bit_register(0x048));
	dbg_printf(DBG_LESS_INFO, "FRAME_RATE = 0x%X\n", read_16bit_register(0x04E));
	dbg_printf(DBG_LESS_INFO, "VT_CTRL = 0x%X\n", read_8bit_register(0x05A));
	dbg_printf(DBG_LESS_INFO, "FRAME_LENGTH = 0x%X\n", read_16bit_register(0x078));
	dbg_printf(DBG_LESS_INFO, "FRAME_COUNTER = 0x%X\n", read_16bit_register(0x050));
}

void cisdp_sensor_stop()
{
	dbg_printf(DBG_LESS_INFO, "FRAME_COUNTER = 0x%X\n", read_16bit_register(0x050));

#ifndef DISABLE_STOPPING_STREAM
    sensordplib_stop_capture();
    sensordplib_start_swreset();
    sensordplib_stop_swreset_WoSensorCtrl();

	bool success = set_state_and_poll(0x202, 0x1, STATE_SW_STANDBY);
	if (!success)
	{
		dbg_printf(DBG_LESS_INFO, "VD56G3 failed to stop streaming\r\n");
	}
	else
	{
		dbg_printf(DBG_LESS_INFO, "VD56G3 stopped streaming\r\n");
	}

    set_mipi_csirx_disable();
#endif
}

void cisdp_get_jpginfo(uint32_t *jpeg_enc_filesize, uint32_t *jpeg_enc_addr)
{
    uint8_t frame_no;
    uint8_t buffer_no = 0;
    uint32_t jpeg_enc_filesize_real;

    hx_drv_xdma_get_WDMA2_bufferNo(&buffer_no);
    hx_drv_xdma_get_WDMA2NextFrameIdx(&frame_no);
    if (frame_no == 0)
    {
        frame_no = buffer_no - 1;
    } else {
        frame_no = frame_no - 1;
    }
    hx_drv_jpeg_get_EncOutRealMEMSize(&jpeg_enc_filesize_real);

    hx_drv_jpeg_get_FillFileSizeToMem(frame_no, g_jpegautofill_addr, jpeg_enc_filesize);
    hx_drv_jpeg_get_MemAddrByFrameNo(frame_no, g_wdma2_baseaddr, jpeg_enc_addr);

    if( jpeg_enc_filesize_real != *jpeg_enc_filesize)
    {
        dbg_printf(DBG_LESS_INFO, "*jpeg_enc_filesize_real(0x%08X) != *jpeg_enc_filesize(0x%08X)\n", jpeg_enc_filesize_real, *jpeg_enc_filesize);

        *jpeg_enc_filesize = jpeg_enc_filesize_real;
    }
}

uint32_t app_get_jpeg_addr()
{
	return g_wdma2_baseaddr;
}

uint32_t app_get_jpeg_sz()
{
    hx_InvalidateDCache_by_Addr((volatile void *)g_jpegautofill_addr, 32);
	return *((uint32_t*)g_jpegautofill_addr);
}

uint32_t app_get_raw_addr()
{
	return g_wdma3_baseaddr;
}

uint32_t app_get_raw_sz()
{
	return OV5647_SENSOR_WIDTH * OV5647_SENSOR_HEIGHT;
}

uint32_t app_get_raw_width() {
		return OV5647_SENSOR_WIDTH;
}

uint32_t app_get_raw_height() {
		return OV5647_SENSOR_HEIGHT;
}

uint32_t app_get_raw_channels() {
	return 1;
}