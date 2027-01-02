///////////////////////////////////////////////////////////////////////////////
// Example, Arduino Library for Seeed Studio MR60BHA2 60GHz mmWave Kit
// Copyright (C) https://muman.ch + https://github.com/mumanchu, 2026.01.02
// If you re-use this software, please include the above copyright notice
// Released under the terms of the BSD 3-Clause License
// For details see github
// https://github.com/mumanchu/MR60BHA2mmWave

#include <Wire.h>

// Standard definitions, there is no need for uint16_t etcetera
typedef unsigned int uint;		// 16 or 32 bits, code should work for both
typedef unsigned long ulong;	// always 32 bits
typedef unsigned short ushort;	// always 16 bits

// Comment this out to remove debug trace output 
#define DEBUG

// Serial port used for MR60BHA1mmWave debug output (derived from Stream)
// the data sent to this port should be displayed on the Serial Monitor
#define SERIAL_MONITOR Serial

// Serial port for the mmWave sensor board, UART0
#define MMWAVE_SERIAL Serial0

#include "MR60BHA2mmWave.h"
MR60BHA2mmWave mmWave;

#include "BH1750LightSensor.h"
BH1750LightSensor bh1750;


// Get ready...
void setup() 
{
	// serial port for the Serial Monitor, USB CDC
	Serial.begin(115200);
	//delay(1000);
	Serial.println("\r\nMR60BHA2 Started...\r\n");
	Serial.flush();

	// BH1750 ambient light sensor
	Wire.begin();
	Wire.setClock(400000);
	Wire.setTimeout(100);
	if (!bh1750.begin(&Wire, 0x23)) {
		Serial.println("bh1750.begin() failed");
		Serial.flush();
		while (1);
	}

	// start first ambient light (lux) measurement
	bh1750.setMeasurementTime(31);
	bh1750.startMeasurement();

	// HLK-LD6002 mmWave sensor
	MMWAVE_SERIAL.begin(115200);
	if (!mmWave.begin(&MMWAVE_SERIAL)) {
		Serial.println("mmWave.begin() failed");
		Serial.flush();
		while (1);
	}

	// ask the mmWave sensor to send its firmware information
	// the response is processed by mmWave.receiveMessage()
	// which puts the data into mmWave.properties
	mmWave.requestFirmwareStatus();
}

// Go!
void loop() 
{
	ulong t = millis();

	// color sequence the RGD LED every 200ms
	static ulong t1 = 0;
	if (t - t1 >= 200) {
		t1 = t;

		// there is no need for an RGB LED  library, the ESP32 contains a 
		// 'Remote Control Transmitter' (RMT) which is used by the built-in 
		// ESP32 method 'rgbLedWrite()'
		// see https://github.com/mumanchu/SerialRGBLed
		// note: the rgb led affects the lux readings if light is reflected
		static ulong rgb = 0x0000000f;		// 0x0f is not too bright
		rgbLedWrite(D1, rgb >> 24, rgb >> 8, rgb);
		rgb <<= 8;
		if (rgb == 0)
			rgb = 0x0000000f;
	}

	// read the lux value every two seconds
	static ulong t2 = 0;
	if (t - t2 >= 2000) {
		t2 = t;

		// if lux measurement is ready, 
		// read it and start the next measurement
		if (bh1750.isReady()) {
			uint lux;
			bh1750.readLux(&lux);
			Serial.printf("\n\rlux = %u ", lux);
			bh1750.startMeasurement();
		}
	}

	// continuously poll the mmWave sensor for messages
	// received messages are processed and the 'mmWave.properties' 
	// structure is updated with the latest values
	// this typically takes 5..20us
	if (mmWave.receiveMessage()) {
		// message received, process changed properties
		processmmWaveProperties();
	}
}

// Do something with new or changed data in mmWave.properties
void processmmWaveProperties()
{
	// use a reference to save typing
	MR60BHA2mmWave::MR60BHA2Properties& p = mmWave.properties;

	// copy of previous properties for change detection
	static MR60BHA2mmWave::MR60BHA2Properties oldp = { 0 };

	// detect lost frames
	// this means mmWave.receiveMessage() is not being called fast enough,
	// another loop() process is taking too long, or communications errors 
	// have occurred (checksum, parity errors, etc).
	if (p.lostFrameCounter && p.lostFrameCounter != oldp.lostFrameCounter) {
		Serial.printf("lostFrameCounter = %lu\n\r", p.lostFrameCounter);
	}

	// TODO 
	// - use the 'bool gotXXX' values to find out which messages have 
	//   been received, set to 'false' when processed
	// - check lastMsgTimestamp to see if sensor is off line
	// - check lostFrameCounter to see if messages are being lost
	// - etc

	// save copy of previous properties for change detection
	memcpy(&oldp, &p, sizeof(MR60BHA2mmWave::MR60BHA2Properties));
}
