		// External clock = 12MHz
		{HX_CIS_I2C_Action_W, 0x0220, 0x00}, // UI.SENSOR_SETTINGS.EXT_CLOCK = 12000000
		{HX_CIS_I2C_Action_W, 0x0221, 0x1b}, // UI.SENSOR_SETTINGS.EXT_CLOCK = 12000000
		{HX_CIS_I2C_Action_W, 0x0222, 0xb7}, // UI.SENSOR_SETTINGS.EXT_CLOCK = 12000000
		{HX_CIS_I2C_Action_W, 0x0223, 0x00}, // UI.SENSOR_SETTINGS.EXT_CLOCK = 12000000

		// MIPI data rate = 12GHz
		{HX_CIS_I2C_Action_W, 0x0224, 0x00},
		{HX_CIS_I2C_Action_W, 0x0225, 0x8C}, 
		{HX_CIS_I2C_Action_W, 0x0226, 0x86}, 
		{HX_CIS_I2C_Action_W, 0x0227, 0x47}, 

		{HX_CIS_I2C_Action_W, 0x0300, 0x68}, // UI.STREAM_STATICS.LINE_LENGTH = 1128
		{HX_CIS_I2C_Action_W, 0x0301, 0x04}, // UI.STREAM_STATICS.LINE_LENGTH = 1128
		{HX_CIS_I2C_Action_W, 0x050C, 0xA8}, // UI.STREAM_CTX0.FRAME_LENGTH = 2216
		{HX_CIS_I2C_Action_W, 0x050D, 0x08}, // UI.STREAM_CTX0.FRAME_LENGTH = 2216

		// Switch polarity on data and clock lanes
		{HX_CIS_I2C_Action_W, 0x030C, 0x48}, 

		// Disable intelligent status lines (ISL)
		{HX_CIS_I2C_Action_W, 0x0326, 0x00},

		// Enable auto-exposure
		{HX_CIS_I2C_Action_W, 0x0500, 0x00}, // UI.STREAM_CTX0.EXPOSURE_MODE = 0

		// Resolution - 800x700: works with 2x binning
		{HX_CIS_I2C_Action_W, 0x0510, 0x02}, // UI.STREAM_CTX0.Y_START = 2
		{HX_CIS_I2C_Action_W, 0x0511, 0x00}, // UI.STREAM_CTX0.Y_START = 2
		{HX_CIS_I2C_Action_W, 0x0512, 0xBC}, // UI.STREAM_CTX0.Y_HEIGHT = 700
		{HX_CIS_I2C_Action_W, 0x0513, 0x02}, // UI.STREAM_CTX0.Y_HEIGHT = 700
		{HX_CIS_I2C_Action_W, 0x0514, 0x02}, // UI.STREAM_CTX0.X_START = 2
		{HX_CIS_I2C_Action_W, 0x0515, 0x00}, // UI.STREAM_CTX0.X_START = 2
		{HX_CIS_I2C_Action_W, 0x0516, 0x20}, // UI.STREAM_CTX0.X_WIDTH = 800
		{HX_CIS_I2C_Action_W, 0x0517, 0x03}, // UI.STREAM_CTX0.X_WIDTH = 800
		{HX_CIS_I2C_Action_W, 0x052E, 0x01}, //0 = Normal, 1 = 2x, 2 = 4x

		// Set GPIO-0 to strobe mode
		{HX_CIS_I2C_Action_W, 0x051D, 0x02}, // UI.STREAM_CTX0.GPIO_0_CTRL.Mode = 2

		