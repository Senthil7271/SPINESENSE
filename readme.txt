/**********************************************************************************************************************
* File Name    : readme.txt
* Description  : Contains general information about Example Project and detailed instructions
**********************************************************************************************************************/

1. Project Overview:
	This project demonstrates the SCI I2C master HAL module APIs on the Renesas BGK-RA6E2 board
	interfacing with THREE independent MPU-6050 6-axis IMUs:
	  - MPU1: Arduino D15 (P100 = SCL0) / D14 (P101 = SDA0) via SCI0 (pin-muxed)
	  - MPU2: Arduino D0  (P410 = SCL0) / D1  (P411 = SDA0) via SCI0 (pin-muxed)
	  - MPU3: Arduino D12 (P110 = SCL9) / D11 (P109 = SDA9) via SCI9 (dedicated hardware channel)

	Each MPU-6050 sits on its own SCL/SDA pin pair (all three can keep AD0=LOW at 0x68; 0x69 is
	also auto-detected). Each sensor is initialized and sampled independently with a 1-second
	delay per MPU, and combined (summed) values are also displayed when 2 or 3 sensors are online.

2. Hardware Requirements:
	1 x Renesas BGK-RA6E2 board
	3 x MPU-6050 breakout modules (e.g., GY-521)
	1 x USB cable (connect debug USB port to host PC)
	Pull-up resistors (1k to 4.7k ohms to 3.3V on each SCL/SDA pair, if not already on the modules)
	Jumper wires

3. Hardware Connections (BGK-RA6E2 Arduino Headers):

	MPU1 (Pins 32 & 31, SCI0)               MPU-6050 #1
	-------------------------               -----------
	D15 / P100 (Pin 32, SCI0 SCL0)          ----> SCL
	D14 / P101 (Pin 31, SCI0 SDA0)          ----> SDA
	D5  / P409 (Pin 20, IRQ6) [Optional]    ----> INT
	3V3 / GND / AD0->GND (0x68)

	MPU2 (Pins 15 & 16, SCI0)               MPU-6050 #2
	-------------------------               -----------
	D0  / P410 (Pin 15, SCI0 SCL0)          ----> SCL
	D1  / P411 (Pin 16, SCI0 SDA0)          ----> SDA
	3V3 / GND / AD0->GND (0x68)

	MPU3 (Pins 27 & 26, SCI9)               MPU-6050 #3
	-------------------------               -----------
	D12 / P110 (Pin 27, SCI9 SCL9)          ----> SCL
	D11 / P109 (Pin 26, SCI9 SDA9)          ----> SDA
	3V3 / GND / AD0->GND (0x68)

4. Segger RTT Block Address:
	Check _SEGGER_RTT in Debug/sci_i2c_master_ek_ra6e2_ep.map after building.
