# Arduino Library for Seeed Studio MR60BHA2 60GHz mmWave Kit (HLK-LD6002)

_** WORK IN PROGRESS ** \
Subject to change without noticing_

<br/>

The Seeed Studio MR60BHA2 is a boxed sensor module containing a Hi-Link HLK-LD6002 60GHz mmWave sensor with an Andar ADT6101P co-processor, a WS2812 RGB LED, a BH1750 ambient light sensor and a XIAO ESP32-C6 microcontroller.

This is an alternative library to the Seeed Studio library. It contains a class for the BH1750 ambient light sensor, and uses the ESP32's built-in _Remote Control Transmitter_ (RMT) for the RGB LED.

This code runs on the XIAO ESP32-C6. It processes the serial messages from the ADT6101P, reads the BH1750 and controls the RGB LED.

The HLK-LD6002 serial protocol is called "Tiny Frame". The messages are not fully described in the document provided on the Seeed Studio Wiki. So here is a link to the full protocol document from Hi-Link: \
https://muman.ch/pub/HLK-LD6002-Communication-Protocol-V1.3.pdf

The example sketch outputs Serial Monitor messages via the XIAO's USB CDC serial port, so you will need to open the sensor case to access the XIAO's USB-C connector. The USB-C connector you can see when the case is closed is only to supply the 5V power for the module.

WiFi and Bluetooth communications ~~will be~~ may be added soon.

Full details of the kit can be found in the Seeed Studio Wiki: \
https://wiki.seeedstudio.com/getting_started_with_mr60bha2_mmwave_kit

TODO pictures

<img height="300" alt="Seeed Studio MR60BHA2" src="images/mr60bha2.jpg" />

My board contained the latest Seeed Studio firwmare version, 1.6.12. So I did not need to update the firmware.

TODO more details here



## Class Reference

TODO 

```cpp
class MR60BHA2mmWave
{
public:
    // Use 1-byte structure member packing to optimize memory use
    #pragma pack(push)
    #pragma pack(1)

    // Target and point cloud data
    struct TargetData {
        float x;        // metres
        float y;        // metres
        //float z;      // metres, z is not implemented
        long dopIdx;    // index (doppler index)
        long clusterId; // ?
    };
    #define MR60BHA2_MAXTARGETS 4    //TODO

    // This structure holds all the data from the polled messages
    struct MR60BHA2Properties
    {
        // Microsecond timestamp of last message received
        ulong lastMsgTimestamp;
        // Frame sequence number of last message received
        uint lastFrameId;
        // Number of lost frames, from frame count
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
        //TODO what does it mean?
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
        float detectionTargetDistance;    // cm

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
        ulong firmwareStatus;       // 04 01 06 0C = 0x0C060104 (04=project_name)
        char firmwareVersion[12];   // "1.6.12" for my board
    };

    #pragma pack(pop)	// back to default structure member packing

    // This structure holds all the data from the polled messages
    MR60BHA2Properties properties;

    bool begin(Stream* stream);
    bool receiveMessage();
    bool sendMessage(int type, const byte* data, int len);
    bool requestFirmwareStatus();
};
```

TODO 

```cpp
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
        HMode = 0x00,   // H_RESOLUTION_MODE   1 lux 120ms
        HMode2 = 0x01,  // H_RESOLUTION_MODE2  0.5 lux 120ms (when under 10 lux)
        LMode = 0x03    // L_RESOLUTION_MODE   4 lux 16ms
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
};
```

## Example Sketch

The example sketch outputs logging data via the XIAO's USB serial port, so you will need to open the sensor case to access the XIAO's USB-C connector. It's easy to open without a tool, just pull the two halves apart by hand.

TODO

### Handling property changes

TODO

### Checking for lost frames and sensor offline


TODO messages are sent very fast, easy to miss them, see `properties.lostFrames` value



## GUI Visualization Tool Application for Windows

There's a nice-looking Windows application from Andar for visualizing data from the mmWave sensor, which is descibed in the HLK-LD6002 User Manual. This uses a "pass through" (gateway) program in the XIAO. It receives characters from the Windows application and sends them to the ADT6161P co-processor, and receives characters from the ADT6161P and sends them to the Windows application. The Windows application thinks it is talking directly to the sensor.

The Windows application implements the Tiny Frame protocol, so it contains [almost] the same code as the MR60BHA2 library.

TODO


## Advantages of This Library

_<what about the disadvantages? - ed>_

TODO

## References

**HLK-LD6002 Tiny Frame Protocol V1.3** \
Reproduced here in case Hi-Link moves (or removes) the document. \
https://muman.ch/pub/HLK-LD6002-Communication-Protocol-V1.3.pdf

**HLK-LD6002 User Manual V1.1** \
https://muman.ch/pub/HLK-LD6002-User-Manual-V1.1.pdf

**Hi-Link Product Page for HLK-LD6002** \
with Download Files section \
https://www.hlktech.net/index.php?id=1180

**Seeed Studio Library for the MR60BHA2** \
https://github.com/Seeed-Projects/Seeed-mmWave-library

**Seeed Studio Wiki** \
https://wiki.seeedstudio.com/getting_started_with_mr60bha2_mmwave_kit/

**Schematic** \
https://files.seeedstudio.com/wiki/mmwave-for-xiao/mr60/sch/mmWave_Sensor_SCH_V1.0.pdf

**XIAO ESP32-C6** \
https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/


## Revision History

| Date       | Version  | Notes      |
|:---------- |:---------| :--------- |
| 2026.12.30 | 0.0.0    | Preliminary, testing in progress... |


<br/>


## Joke of the Week 

When you breathe, you respire. When you don't breathe, you expire.


