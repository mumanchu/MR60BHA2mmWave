#pragma once

///////////////////////////////////////////////////////////////////////////////
// Arduino-style class for Seeed Studio MR60BHA2 60GHz mmWave Sensor Kit
// Andar ADTM6101PJDM41P02, with Hi-Link HLK-LD6002 and ADT6101P
// Copyright (C) https://muman.ch + https://github.com/mumanchu, 2027.01.01
// If you re-use this software, please include the above copyright notice
// Released under the terms of the BSD 3-Clause License
// Full details are on github:
// https://github.com/mumanchu/MR60BHA2mmWave
/*
HLK-LD6002 Data Sheet
https://muman.ch/pub/HLK-LD6002-Communication-Protocol-V1.3.pdf

Seeed Studio Wiki
https://wiki.seeedstudio.com/getting_started_with_mr60bha2_mmwave_kit/

Schematic
https://files.seeedstudio.com/wiki/mmwave-for-xiao/mr60/sch/mmWave_Sensor_SCH_V1.0.pdf

Hi-Link HLK-LD6002 Files
https://drive.google.com/drive/folders/1oMJYYOvhXx9uJD9SCkCsjMzLqdOg7AqR

Andar ADTM6101PJDM41P02 mmWave Board
https://www.andartechs.com/en-us/products/adtm6101pjdm41p02
*/

#ifndef SERIAL_MONITOR
#define SERIAL_MONITOR Serial
#endif

#ifdef DEBUG
#define MR60BHA2_PRINT(s)   { SERIAL_MONITOR.print(s); }
#define MR60BHA2_PRINTLN(s) { SERIAL_MONITOR.println(s); }
#else 
#define MR60BHA2_PRINT(s)
#define MR60BHA2_PRINTLN(s)
#endif

class MR60BHA2mmWave
{
public:
	// Use 1-byte structure member packing to optimize memory use
	#pragma pack(push)
	#pragma pack(1)

	// Target and point cloud data
	struct TargetData {
		float x;		// metres
		float y;		// metres
		long dopIdx;	// index (doppler index)
		long clusterId;	// identifies the target (person) being tracked
	};
	#define MR60BHA2_MAXTARGETS 3	// up to 3 targets

	// This structure holds all the data from the polled messages
	struct MR60BHA2Properties
	{
		// Microsecond timestamp of last message received
		ulong lastMsgTimestamp;
		// Frame sequence number of last message received
		uint lastFrameId;
		// Number of lost frames, from message frame counts
		ulong lostFrameCounter;

		// Target Object Data 0x0A04
		bool gotTargetData;
		ulong targetDataCount;
		TargetData targetData[MR60BHA2_MAXTARGETS];

		// Point Cloud Data 0x0A08
		bool gotPointCloudData;
		ulong pointCloudDataCount;
		TargetData pointCloudData[MR60BHA2_MAXTARGETS];
	
		// Report Phase Measurement Result 0x0A13
		// the isolated phase shift (in radians) of the reflected radar
		// waves from the micromotions of breathing and heart beat
		bool gotPhaseMeasurements;
		float totalPhase;
		float breathPhase;
		float heartPhase;

		// Report Respiration Rate 0x0A14
		bool gotBreatingRate;
		float breathingRate;

		// Report heart rate 0x0A15
		bool gotHeartRate;
		float heartRate;

		// Report detection target distance 0x0A16
		bool gotDetectionTargetDistance;
		bool detectionTargetDistanceValid;
		float detectionTargetDistance;		// cm

		// Report tracked target position 0x0A17
		bool gotTargetPosition;
		float targetPositionX;
		float targetPositionY;

		// Internal status/tracking phase indicator? 0x0A29 (undocumented)
		bool gotTrackingStatusIndicator;
		short trackingStatusIndicator;

		// Report Human Detection 0x0F09 
		bool gotPresenceDetected;
		bool presenceDetected;

		// Report Firmware Status 0xFFFF
		bool gotFirmwareStatus;
		ulong firmwareStatus;		// 04 01 06 0C = 0x0C060104 (04=project_name)
		char firmwareVersion[12];	// "1.6.12" for my board
	};

	#pragma pack(pop)	// back to default structure member packing

	// This structure holds all the data from the polled messages
	MR60BHA2Properties properties;

	bool begin(Stream* stream);
	bool receiveMessage();
	bool sendMessage(int type, const byte* data, int len);
	bool requestFirmwareStatus();

protected:
	// override this to process messages yourself
	virtual bool processMessage();

	// For processByte()
	Stream* stream;
	uint rxIndex;
	byte rxMsg[64];
	uint rxChecksum;
	uint rxFrameId;
	uint rxDataLength;
	uint rxDataType;
	uint lastFrameId;

	bool processByte(byte b);
	bool getTargetData(TargetData* targetData, uint count);
	byte checksum(const byte* data, int len);
};


// Initiation
bool MR60BHA2mmWave::begin(Stream* stream)
{
	this->stream = stream;

	// set all properties to 0/false
	memset(&properties, 0, sizeof(properties));
	rxIndex = 0;
	lastFrameId = 0;

	// clear the receive buffer
	while (stream->available())
		stream->read();

	return true;
}

// Poll sensor and receive the next message
// this typically takes 5..20us (microseconds)
bool MR60BHA2mmWave::receiveMessage()
{
	while (stream->available()) {
		int b = stream->read();
		if (b < 0)
			break;
		if (processByte((byte)b)) {
			processMessage();
			return true;
		}
	}
	return false;
}

/*
Simple State machine to receive and validate messages, 
uses rxIndex (byte #) for the state, processes one byte at a time

Message Frame
  0      1       2       3      4      5     6     7             8         len+8
| 0x01 | frame-counter | data-length | data-type | header-csum | data... | data-csum |
| byte | msb     lsb   | msb    lsb  | msb   lsb |    byte     |  bytes  |   byte    |
*/
bool MR60BHA2mmWave::processByte(byte b)
{
	#ifdef DEBUG
	// show bytes received
	if (rxIndex == 0 && b == 0x01)
		Serial.println();
	Serial.printf("%02X ", b);
	#endif

	// wait for start-of-frame (SOF) character
	if (rxIndex == 0) {
		if (b != 0x01) {
			// byte not in frame
			return false;
		}
		// timestamp is for start of message
		properties.lastMsgTimestamp = micros();
		rxChecksum = 0;
	}

	// buffer the message
	if (rxIndex == sizeof(rxMsg)) {
		MR60BHA2_PRINTLN("rx buffer overflow");
		rxIndex = 0;		// resets the state machine
		return false;
	}
	rxMsg[rxIndex++] = b;

	// receiving the header
	if (rxIndex < 8) {
		rxChecksum ^= b;	// accumulate the header checksum
		return false;
	}
	if (rxIndex == 8) {

		// header received
		if ((byte)(~rxChecksum) != b) {
			MR60BHA2_PRINTLN("bad header checksum");
			rxIndex = 0;
			return false;
		}
		// get header data
		rxFrameId = (rxMsg[1] << 8) + rxMsg[2];
		rxDataLength = (rxMsg[3] << 8) + rxMsg[4];
		if (rxDataLength == 0 || rxDataLength > sizeof(rxMsg) + 9) {
			MR60BHA2_PRINTLN("invalid rxDataLength");
			rxIndex = 0;
			return false;
		}
		rxDataType = (rxMsg[5] << 8) + rxMsg[6];
		rxChecksum = 0;		// get ready for data checksum
		return false;
	}

	// receiving the data
	if (rxIndex == rxDataLength + 9) {

		// full message received
		if ((byte)(~rxChecksum) != b) {
			MR60BHA2_PRINTLN("bad data checksum");
			rxIndex = 0;
			return false;
		}
		// check for lost frames
		// note: rxFrameId is set to zero when sensor's RST button is pressed
		ulong df = rxFrameId - properties.lastFrameId - 1;
		if (df != 0 && properties.lastFrameId != 0 && rxFrameId != 0)
			properties.lostFrameCounter += df;
		properties.lastFrameId = rxFrameId;

		rxIndex = 0;		// reset for the next message
		return true;		// true = valid message received
	}
	rxChecksum ^= b;		// accumulate the data checksum
	return false;			// false = message not received yet
}

// Process the received message in rxMsg and update the 'properties' structure
bool MR60BHA2mmWave::processMessage()
{
	byte* data = rxMsg + 8;

	switch (rxDataType) {
	case 0x0100:			// "breath rate = n.000000"  "heart rate = n.000000"
		data[rxDataLength] = '\0';		// terminate the string
		//TODO use this or ignore it?
		break;

	case 0x0A04:			// Report Human Target Position
		properties.targetDataCount = *(ulong*)data;
		getTargetData(properties.targetData, properties.targetDataCount);
		properties.gotTargetData = true;
		break;

	case 0x0A08:			// Report Point Cloud Detection
		properties.pointCloudDataCount = *(ulong*)data;
		getTargetData(properties.pointCloudData, properties.pointCloudDataCount);
		properties.gotPointCloudData = true;
		break;

	case 0x0A13:			// Report Phase Measurement Result
		properties.totalPhase  = *(float*)data;
		properties.breathPhase = *(float*)(data + 4);
		properties.heartPhase  = *(float*)(data + 8);
		properties.gotPhaseMeasurements = true;
		break;

	case 0x0A14:			// Report Respiration Rate
		properties.breathingRate = *(float*)data;
		properties.gotBreatingRate = true;
		break;

	case 0x0A15:			// Report Heart Rate
		properties.heartRate = *(float*)data;
		properties.gotHeartRate = true;
		break;

	case 0x0A16:			// Report detection target distance
		properties.detectionTargetDistanceValid = *data != 0;
		properties.detectionTargetDistance = *(float*)(data + 4);
		properties.gotDetectionTargetDistance = true;
		break;

	case 0x0A17:			// Report Tracked Target Position
		properties.targetPositionX = *(float*)(data);
		properties.targetPositionY = *(float*)(data + 4);
		properties.gotTargetPosition = true;
		break;

	case 0x0A29:			// Internal status/tracking phase indicator? (undocumented)
		properties.trackingStatusIndicator = *(ushort*)data;
		properties.gotTrackingStatusIndicator = true;
		break;

	case 0x0F09:			// Human Presence Detection
		properties.presenceDetected = *data != 0;
		properties.gotPresenceDetected = true;
		break;

	case 0xFFFF:			// Query Firmware Status
		properties.firmwareStatus = *(ulong*)data;
		properties.gotFirmwareStatus = true;
		sprintf(properties.firmwareVersion, "%u.%u.%u", data[1], data[2], data[3]);
		MR60BHA2_PRINT("firmware version = ");
		MR60BHA2_PRINTLN(properties.firmwareVersion);
		break;

	default:
		MR60BHA2_PRINTLN("unknown data type");
		return false;
	}
	return true;
}

// Get the target data from an 0x0A04 or 0x0A08 message
bool MR60BHA2mmWave::getTargetData(TargetData* targetData, uint count)
{
	memset(targetData, 0, sizeof(TargetData) * MR60BHA2_MAXTARGETS);

	if (count > MR60BHA2_MAXTARGETS) {
		MR60BHA2_PRINTLN("invalid target count");
		return false;
	}
	int expectedLength = 4 + (count * 16);
	if (expectedLength != rxDataLength) {
		MR60BHA2_PRINTLN("invalid target data length");
		return false;
	}
	byte* pd = rxMsg + 8 + 4;

	for (int i = 0; i < count; ++i) {
		TargetData* pt = targetData + i;
		pt->x = *(float*)pd;
		pt->y = *(float*)(pd + 4);
		pt->dopIdx = *(long*)(pd + 8);
		pt->clusterId = *(long*)(pd + 12);
		pd += 16;
	}
	return true;
}

// Construct the header and send a message to the sensor
bool MR60BHA2mmWave::sendMessage(int type, const byte* data, int len)
{
	#ifdef DEBUG
	SERIAL_MONITOR.printf("\n\r>>> %04X\n\r", type);
	#endif
	
	// frame counter increments for each message, rolls over at 0xFFFF
	static unsigned short fctr = 0x0000;

	byte header[8] = {
		0x01,
		(byte)(fctr >> 8), (byte)fctr,
		(byte)(len >> 8),  (byte)len,
		(byte)(type >> 8), (byte)type,
		0x00 
	};
	header[7] = checksum(header, 7);
	byte dataCsum = checksum(data, len);

	stream->write(header, 8);
	if (data != NULL && len > 0) {
		stream->write(data, len);
		stream->write(dataCsum);
	}
	++fctr;

SERIAL_MONITOR.println();
for (int i = 0; i < 8; ++i) {
	SERIAL_MONITOR.printf("%02X ", header[i]);
}
SERIAL_MONITOR.println();


	return true;
}

// Calculate the simple 8-bit XOR checksum
byte MR60BHA2mmWave::checksum(const byte* data, int len)
{
	int checksum = 0;		// start with 0
	for (int i = 0; i < len; ++i)
		checksum ^= *data++;
	return (byte)(~checksum);
}

// Ask for the firmware status (firmware version)
// The response comes back after several report messages, 
// 'properties.gotFirmwareStatus' is set when the response has 
// been received and 'properties.firmwareStatus' is valid, see
// processMessage().
bool MR60BHA2mmWave::requestFirmwareStatus()
{
	properties.gotFirmwareStatus = false;
	return sendMessage(0xFFFF, NULL, 0);
}

