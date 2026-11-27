/*
 * INA3221.c
 *
 *  Created on: Nov 26, 2026
 *      Author: andrew-kenardi
 */


#include "INA3221.h"
#include "main.h"

#define VBUS_LSB 8
#define SHUNT_LSB 40 //uV

static const uint8_t ctCode[]   = { 4, 0, 1, 2, 3, 4, 5, 6, 7 };
static const uint8_t modeCode[] = { 7, 0, 1, 2, 3, 5, 6, 7 };

static const uint32_t i2c_timeout = 100;

static HAL_StatusTypeDef readMemPoll(INA3221_HandleTypeDef* s, uint8_t reg, uint8_t* data, uint16_t size){
	return HAL_I2C_Mem_Read(s->hi2c, s->addr8, reg, I2C_MEMADD_SIZE_8BIT, data, size, i2c_timeout);
}

static HAL_StatusTypeDef writeMemPoll(INA3221_HandleTypeDef* s, uint8_t reg, uint8_t* data, uint16_t size){
	return HAL_I2C_Mem_Write(s->hi2c, s->addr8, reg, I2C_MEMADD_SIZE_8BIT, data, size, i2c_timeout);
}

static uint16_t convEndian(uint8_t data[2]){
	uint16_t convData = ((uint16_t)data[0] << 8) | data[1];
	return convData;
}

static void buildInt16(uint16_t dataWrite, uint8_t dataArr[2]) {
    dataArr[0] = (uint8_t)(dataWrite >> 8);
    dataArr[1] = (uint8_t)(dataWrite & 0xFF);
}

static int16_t shiftLeft3Bit(uint16_t data){
	return ((int16_t)data) << 3;
}

static int16_t shiftRight3Bit(uint16_t data){
	return ((int16_t)data) >> 3;
}

HAL_StatusTypeDef INA3221_Reset(INA3221_HandleTypeDef* s){
	uint8_t dataArr[2];
	buildInt16(0x8000, dataArr);
	return writeMemPoll(s, CONFIGURATION_REG, dataArr, 2);
}

static HAL_StatusTypeDef setWarningReg(INA3221_HandleTypeDef* s){
	uint16_t dataWrite;
	uint8_t dataArr[2];

	for (uint8_t i = 0; i < 3; i++) {
	    if (s->channel[i].shuntValue == 0.0f) s->channel[i].shuntValue = 0.01f;
	    if (s->channel[i].criticalAlertAmpLimit < 0.0f) return HAL_ERROR;

	    if (s->channel[i].criticalAlertAmpLimit == 0.0f) {
	        dataWrite = 0x7FF8;                         // tidak diisi -> nonaktif
	    } else {
	        float uV = s->channel[i].criticalAlertAmpLimit * s->channel[i].shuntValue * 1e6f;
	        if (uV >= 163800.0f) return HAL_ERROR;      // melebihi full-scale

	        uint16_t counts = (uint16_t)(uV / 40.0f + 0.5f);
	        if (counts == 0) return HAL_ERROR;          // terlalu kecil untuk resolusi

	        dataWrite = (uint16_t)shiftLeft3Bit(counts);
	    }

	    buildInt16(dataWrite, dataArr);
	    if (writeMemPoll(s, CRIT_REG(i+1), dataArr, 2) != HAL_OK)
	        return HAL_ERROR;
	}

	for (uint8_t i = 0; i < 3; i++) {
	    if (s->channel[i].shuntValue == 0.0f) s->channel[i].shuntValue = 0.01f;
	    if (s->channel[i].warningAlertAmpLimit < 0.0f) return HAL_ERROR;

	    if (s->channel[i].warningAlertAmpLimit == 0.0f) {
	        dataWrite = 0x7FF8;                         // tidak diisi -> nonaktif
	    } else {
	        float uV = s->channel[i].warningAlertAmpLimit * s->channel[i].shuntValue * 1e6f;
	        if (uV >= 163800.0f) return HAL_ERROR;

	        uint16_t counts = (uint16_t)(uV / 40.0f + 0.5f);
	        if (counts == 0) return HAL_ERROR;

	        dataWrite = (uint16_t)shiftLeft3Bit(counts);
	    }

	    buildInt16(dataWrite, dataArr);
	    if (writeMemPoll(s, WARN_REG(i+1), dataArr, 2) != HAL_OK)
	        return HAL_ERROR;
	}

	return HAL_OK;
}


static HAL_StatusTypeDef setConfiguration(INA3221_HandleTypeDef* s){
    if (s->hi2c == NULL) return HAL_ERROR;
    if (s->avgSampleMode    > AVG_SAMPLE_1024)    return HAL_ERROR;
    if (s->vBusConvTimeMode > VBUS_CONV_TIME_8244US)   return HAL_ERROR;
    if (s->vShuntConvTimeMode > VSHUNT_CONV_TIME_8244US) return HAL_ERROR;
    if (s->operatingMode    > MODE_BOTH_CONTINUOUS) return HAL_ERROR;

    s->addr8 = (uint8_t)((0x40 + s->a0Pin) << 1);

    uint16_t cfg = 0;
        for (int i = 0; i < 3; i++)
            if (s->channel[i].enable) cfg |= (uint16_t)(1u << (14 - i));
        cfg |= (uint16_t)(s->avgSampleMode << 9);
        cfg |= (uint16_t)(ctCode[s->vBusConvTimeMode]   << 6);
        cfg |= (uint16_t)(ctCode[s->vShuntConvTimeMode] << 3);
        cfg |= modeCode[s->operatingMode];

        uint8_t d[2] = { (uint8_t)(cfg >> 8), (uint8_t)(cfg & 0xFF) };
        return HAL_I2C_Mem_Write(s->hi2c, s->addr8, CONFIGURATION_REG,
                                 I2C_MEMADD_SIZE_8BIT, d, 2, 20);
}


HAL_StatusTypeDef INA3221_Init(INA3221_HandleTypeDef* s){
	uint8_t data[2];
	HAL_StatusTypeDef ret;

	s->addr8 = (uint8_t)((0x40 + s->a0Pin) << 1);

	//Who am I
	ret = readMemPoll(s, DIE_ID_REG, data, 2);
	if(convEndian(data) != 0x3220 || ret != HAL_OK) return HAL_ERROR;

	if(setWarningReg(s) != HAL_OK) return HAL_ERROR;
	if(setConfiguration(s) != HAL_OK) return HAL_ERROR;

	return HAL_OK;
}

HAL_StatusTypeDef INA3221_readChannelShuntPoll(INA3221_HandleTypeDef* s, uint8_t ch){
	uint8_t data[2];
	if (ch < 1 || ch > 3) return HAL_ERROR;
	if (readMemPoll(s, SHUNT_REG(ch), data, 2) != HAL_OK) return HAL_ERROR;

	float mV = (float)shiftRight3Bit(convEndian(data)) * SHUNT_LSB / 1000.0f;
	s->channel[ch-1].shuntVoltage = mV;
	s->channel[ch-1].current = mV / s->channel[ch-1].shuntValue;              // mV
	return HAL_OK;
}

HAL_StatusTypeDef INA3221_readChannelBusPoll(INA3221_HandleTypeDef* s, uint8_t ch){
	uint8_t data[2];
	if (ch < 1 || ch > 3) return HAL_ERROR;
	if (readMemPoll(s, VBUS_REG(ch), data, 2) != HAL_OK) return HAL_ERROR;

	s->channel[ch-1].busVoltage = (float)shiftRight3Bit(convEndian(data)) * VBUS_LSB; // mV
	return HAL_OK;
}

HAL_StatusTypeDef INA3221_readAllChannelPoll(INA3221_HandleTypeDef* s){
	uint8_t dataArr[12];
	if (readMemPoll(s, SHUNT_REG(1), dataArr, 12) != HAL_OK) return HAL_ERROR;

	for (uint8_t i = 0; i < 3; i++) {
		if (!s->channel[i].enable) continue;
		float mV = (float)shiftRight3Bit(convEndian(&dataArr[4*i])) * SHUNT_LSB / 1000.0f;
		s->channel[i].shuntVoltage = mV;
		s->channel[i].current      = mV / s->channel[i].shuntValue;
		s->channel[i].busVoltage   = (float)shiftRight3Bit(convEndian(&dataArr[4*i + 2])) * VBUS_LSB;
	}
	return HAL_OK;
}




