#pragma once

///////////////////////////////////////////////////////////////////////////////
// BH1750 Light Sensor with I2C interface
// Copyright (C) muman.ch + github.com/mumanchu, 2026.12.29
// info@muman.ch
/*
See the muman blog for details
https://muman.ch/muman/index.htm?muman-light-sensors.htm#muman-bh1750

BH1750 Data Sheet
https://www.mouser.com/datasheet/2/348/bh1750fvi-e-186247.pdf

Typical BH1750 Module
https://www.bastelgarage.ch/bh1750-gy-302-digital-light-sensor-light-intensity-sensor-with-i2c
*/

#include <Wire.h>

// for debug output
#ifndef LOGERROR
#ifdef DEBUG
#define LOGERROR(s) { Serial.println(s); Serial.flush(); }
#else
#define LOGERROR(s)
#endif
#endif


class BH1750LightSensor
{
public:
	// enums for startMeasurement(MODE mode, RESOLUTION resolution)
	// saves defining the usual CONTINUOUS_H_RESOLUTION_MODE etc.
	enum BH1750Mode {
		Continuous = 0x10,
		OneTime = 0x20
	};
	enum BH1750Resolution {
		HMode = 0x00,	// H_RESOLUTION_MODE   1 lux 120ms
		HMode2 = 0x01,	// H_RESOLUTION_MODE2  0.5 lux 120ms (when under 10 lux)
		LMode = 0x03	// L_RESOLUTION_MODE   4 lux 16ms
	};

	bool begin(TwoWire* wire, int i2cAddress);
	bool resetDataRegister();
	bool powerOn();
	bool powerOff();
	bool setMeasurementTime(uint mt);
	bool startMeasurement(BH1750Mode mode = OneTime, BH1750Resolution resolution = HMode);
	bool isReady();
	bool readLux(uint* lux);
	bool getConversionTimes(ulong* msHMODE, ulong* msLMODE);

protected:
	TwoWire* wire;
	int i2cAdds;
	ulong startTime;
	uint conversionTime;
	uint mtReg;
	BH1750Resolution res;

	bool getTime(ulong* t);
	bool writeByte(byte b);
	bool readData(uint* w);
};


// i2cAddress : ADDR=L 0x23, ADDR=H 0x5C
bool BH1750LightSensor::begin(TwoWire* twoWire, int i2cAddress)
{
	wire = twoWire;
	i2cAdds = i2cAddress;
	mtReg = 69;
	startTime = 0;
	conversionTime = 0;
	res = HMode;
	if (!powerOn())
		return false;
	return resetDataRegister();
}

// Reset the raw data register value to 0
// does nothing if in power down mode
inline bool BH1750LightSensor::resetDataRegister()
{
	return writeByte(0x07);
}

// Power on = waiting for start measurement command
inline bool BH1750LightSensor::powerOn()
{
	return writeByte(0x01);
}

// Power off = measurement inactive
// I2C still works, but resetDataRegister() command is disabled
inline bool BH1750LightSensor::powerOff()
{
	return writeByte(0x00);
}

// Adjust the sensitivity by setting the measurement time 
// This also affects the maximum lux value which can be registered.
//   min = default * 0.45 = 31, max HMODE lux = 121512
//   default = 69, max HMODE lux = 54612
//   max = default * 3.68 = 254, max HMODE lux = 14800
bool BH1750LightSensor::setMeasurementTime(uint mt)
{
	if (mt < 31 || mt > 254)
		return false;
	mtReg = mt;
	if (writeByte(0x40 | (mt >> 5)))
		return writeByte(0x60 | (mt & 0x1f));
	return false;
}

// Start a ONE_SHOT conversion or start CONTINUOUS conversions
// the chip powers off after a ONE_TIME conversion
// CONTINUOUS conversions continue indefinitely
// resolution = HMODE | HMODE2 | LMODE
bool BH1750LightSensor::startMeasurement(BH1750Mode mode, BH1750Resolution resolution)
{
	res = resolution;

	// set conversion time according to resolution and measurement time
	// use default worst-case conversion time according to resolution
	uint ms = resolution == BH1750Resolution::LMode ? 24 : 180;
	conversionTime = (ms * mtReg) / 69;
	startTime = millis();

	return writeByte(mode | resolution);
}

// Call this after startMeasurement() to see if the reading is ready
// uses a timer and the conversion time set up by startMeasurement()
bool BH1750LightSensor::isReady()
{
	return (millis() - startTime) > conversionTime;
}


// Returns the lux value, adjusted for measurement time and resolution
bool BH1750LightSensor::readLux(uint* lux)
{
	startTime = millis();

	uint w;
	if (!readData(&w))
		return false;

	// note: measurement accuracy = 0.96 .. 1.44, default = 1.2
	// this could be adjusted as a calibration factor

	#if 0
	// do it in floating point?
	float luxf = ((float)w / 1.2f);
	if (mtReg != 69 && mtReg != 0)
		luxf *= 69.0f / mtReg;
	if (res == HMode2)
		luxf /= 2.0f;
	Serial.printf("%.04f\n\r", luxf);
	#endif

	// lux = w / 1.2, as rounded-up integer
	uint ilux = (((ulong)w * 100) + 49) / 120;

	// adjust for measurement time
	if (mtReg != 69 && mtReg != 0) {
		ulong mt = (69 * 1000) / mtReg;
		ilux = ((ilux * mt) + 499) / 1000;
	}
	if (res == HMode2)
		ilux >>= 1;		// divide by 2  <<< max lux is 32767?

	*lux = ilux;
	return true;
}


// Returns the long and short measurement times in ms by timing how 
// long it takes to read a non-zero raw value after startMeasurement().
// Do not do this if the lux reading really is 0 (pitch black)!
// The measurement times are affected by setMeasurementTime(uint mt).
// See the example sketch.
// These are the typical values for various measurement times
//   mtReg         HMODE LMODE
//   minimum 31  = 56    8
//   default 69  = 120   16
//   maximum 254 = 442   56
bool BH1750LightSensor::getConversionTimes(ulong* msHMODE, ulong* msLMODE)
{
	powerOn();
	resetDataRegister();
	startMeasurement(BH1750Mode::OneTime, BH1750Resolution::HMode);
	if (!getTime(msHMODE))
		return false;
	powerOn();
	resetDataRegister();
	startMeasurement(BH1750Mode::OneTime, BH1750Resolution::LMode);
	if (!getTime(msLMODE))
		return false;
	return true;
}

bool BH1750LightSensor::getTime(ulong* t)
{
	*t = 0;
	ulong start = millis();
	ulong elapsed = 0;
	while (1) {
		elapsed = millis() - start;
		if (elapsed > 1000) {
			// maybe the lux reading really is 0
			LOGERROR("timeout");
			return false;
		}
		uint w;
		if (!readData(&w))
			return false;
		if (w != 0)
			break;
	}
	*t = elapsed;
	return true;
}

// Internal methods

bool BH1750LightSensor::writeByte(byte b)
{
	wire->beginTransmission(i2cAdds);
	if (wire->write(b) != 1) {
		LOGERROR("write failed");
		return false;
	}
	if (wire->endTransmission() != 0) {
		LOGERROR("endtx failed");
		return false;
	}
	return true;
}

bool BH1750LightSensor::readData(uint* w)
{
	if (wire->requestFrom(i2cAdds, 2) != 2) {
		LOGERROR("requestFrom failed");
		return false;
	}
	byte data[2];
	if (wire->readBytes(data, 2) != 2) {
		LOGERROR("readBytes failed");
		return false;
	}

	// NOTE! MS byte first, it's big-startian (or is it little-endian?)
	*w = (data[0] << 8) + data[1];

	return true;
}

