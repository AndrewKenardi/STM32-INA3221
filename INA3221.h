/*
 * INA3221.h
 *
 *  Created on: Nov 26, 2026
 *      Author: andrew-kenardi
 */

#ifndef INC_INA3221_H_
#define INC_INA3221_H_

#include "i2c.h"
	#include "main.h"
#include <stdbool.h>

#define ENABLE 1
#define DISABLE 0

typedef enum {
    AVG_SAMPLE_1 = 0,           // default
    AVG_SAMPLE_4,
    AVG_SAMPLE_16,
    AVG_SAMPLE_64,
    AVG_SAMPLE_128,
    AVG_SAMPLE_256,
    AVG_SAMPLE_512,
    AVG_SAMPLE_1024
} AVERAGE_SAMPLE_t;

typedef enum {
    VBUS_CONV_TIME_DEFAULT = 0,
    VBUS_CONV_TIME_140US,
    VBUS_CONV_TIME_204US,
    VBUS_CONV_TIME_332US,
    VBUS_CONV_TIME_588US,
    VBUS_CONV_TIME_1100US,
    VBUS_CONV_TIME_2116US,
    VBUS_CONV_TIME_4156US,
    VBUS_CONV_TIME_8244US
} VBUS_CONV_TIME_t;

typedef enum {
    VSHUNT_CONV_TIME_DEFAULT = 0,
    VSHUNT_CONV_TIME_140US,
    VSHUNT_CONV_TIME_204US,
    VSHUNT_CONV_TIME_332US,
    VSHUNT_CONV_TIME_588US,
    VSHUNT_CONV_TIME_1100US,
    VSHUNT_CONV_TIME_2116US,
    VSHUNT_CONV_TIME_4156US,
    VSHUNT_CONV_TIME_8244US
} VSHUNT_CONV_TIME_t;

typedef enum {
    MODE_DEFAULT = 0,
    MODE_POWER_DOWN,
    MODE_SHUNT_SINGLE,
    MODE_BUS_SINGLE,
    MODE_BOTH_SINGLE,
    MODE_SHUNT_CONTINUOUS,
    MODE_BUS_CONTINUOUS,
    MODE_BOTH_CONTINUOUS
} OPERATING_MODE_t;

typedef enum {
    A0_GND = 0,                 // default -> 0x40
    A0_VS,                      // 0x41
    A0_SDA,                     // 0x42
    A0_SCL                      // 0x43
} A0_PIN_t;

typedef struct{
	bool enable;

	float shuntVoltage; // mV
	float busVoltage;   // mV
	float current;      // mA

	/*
	 * Amp = A, Volt = V
	 */
	float powerValidAmpLimit, powerValidVoltLimit;
	float warningAlertAmpLimit;
	float criticalAlertAmpLimit;

	float shuntValue;

}INA3221_Channel_HandleTypedef;

typedef struct{

	I2C_HandleTypeDef *hi2c;
	A0_PIN_t          a0Pin;
	INA3221_Channel_HandleTypedef channel[3];

	AVERAGE_SAMPLE_t avgSampleMode;
	VBUS_CONV_TIME_t vBusConvTimeMode;
	VSHUNT_CONV_TIME_t vShuntConvTimeMode;

	OPERATING_MODE_t operatingMode;


	uint8_t addr8;
}INA3221_HandleTypeDef;

/* Register Addresses */
#define CONFIGURATION_REG                0x00U
#define SHUNT_REG(n)    		 	     (0x01 + 2*((n)-1))
#define VBUS_REG(n)                      (0x02 + 2*((n)-1))
#define CRIT_REG(n)     		         (0x07 + 2*((n)-1))
#define WARN_REG(n)     		         (0x08 + 2*((n)-1))
#define SHUNT_VOLTAGE_SUM_REG            0x0DU
#define SHUNT_VOLTAGE_SUM_LIMIT_REG      0x0EU
#define MASK_ENABLE_REG                  0x0FU
#define POWER_VALID_UPPER_LIMIT_REG      0x10U
#define POWER_VALID_LOWER_LIMIT_REG      0x11U
#define MANUFACTURER_ID_REG              0xFEU
#define DIE_ID_REG                       0xFFU

HAL_StatusTypeDef INA3221_Reset(INA3221_HandleTypeDef* s);
HAL_StatusTypeDef INA3221_Init(INA3221_HandleTypeDef* s);
HAL_StatusTypeDef INA3221_readChannelShuntPoll(INA3221_HandleTypeDef* s, uint8_t ch);
HAL_StatusTypeDef INA3221_readChannelBusPoll(INA3221_HandleTypeDef* s, uint8_t ch);
HAL_StatusTypeDef INA3221_readAllChannelPoll(INA3221_HandleTypeDef* s);


#endif /* INC_INA3221_H_ */
