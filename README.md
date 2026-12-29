# Arduino Library for Seeed Studio MR60BHA2 60GHz mmWave Kit (HLK-LD6002)

_** WORK IN PROGRESS ** Subject to change without noticing_

<br/>

The MR60BHA2 is a boxed sensor module containing an HLK-LD6002 60GHz mmWave sensor with an ADT6101P mmWave processor, a WS2812 RGB LED, a BH1750 ambient light sensor and a XIAO ESP32-C6 processor.

This is an alternative library to the Seeed Studio library. It contains a class for the BH1750 ambient light sensor, and uses the ESP32's built-in _Remote Control Transmitter_ (RMT) for the RGB LED.

This code runs on the XIAO ESP32-C6. It processes the serial messages from the ADT6101P, reads the BH1750 and controls the RGB LED.

The serial protocol is called "Tiny Frame". This is not fully described in the document provided on the Seeed Studio Wiki. So here is a link to the full protocol document from Hi-Link: \
https://muman.ch/pub/HLK-LD6002-Communication-Protocol-V1.3.pdf

The example sketch outputs logging data via the XIAO's USB serial port, so you will need to open the sensor case to access the XIAO's USB-C connector. The USB-C connector you can see when the case is closed is only to supply the 5V power for the module.

WiFi and Bluetooth communications ~~will be~~ may be added soon.


Full details of the kit can be found in the Seeed Studio Wiki: \
https://wiki.seeedstudio.com/getting_started_with_mr60bha2_mmwave_kit

TODO pictures

<img height="300" alt="Seeed Studio MR60BHA2" src="images/mr60bha2.jpg" />

My board contained the latest Seeed Studio firwmare version, 1.6.12. So I did not need to do a firmware update.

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
    struct TargetData
    {
        float x;        // metres
        float y;        // metres
        //float z;      // metres, z is not implemented
        long dopIdx;    // index (doppler index)
        long clusterId; // ?
    };
    #define MR60BHA2_MAXTARGETS 4 

    // This structure holds all the data from the polled messages
    struct MR60BHA2Properties
    {
        // Millisecond timestamp of last message received
        ulong lastMsgTimestamp;

        // Sequence number of last message received
        uint lastFrameCount;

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


## Windows Application

There's a nice-looking Windows application for testing the mmWave sensor, which uses a "pass through" (gateway) program in the XIAO. This receives characters from the Windows application and sends them to the ADT6161P, and receives characters from the ADT6161P and sends them to the Windows application.

The Windows application implements the Tiny Frame protocol, so it basically contains the same code as the MR60BHA2 library.


TODO
<!--

## Communications Bug?

The mmWave sensor outputs an undocumented message with data type 0x0100. This contains a text message, either "breath rate = n.000000" or "heart rate = n.000000". (There's no need for a float value, it's an integer.)

Sending this message seems to disrupt the communications. Several messages are lost (thay are not sent), and transmission resumes half way through a subsequent message.

You can see this in the log below, from the example sketch. The "breath rate = 88.000000" message is received at 14546 milliseconds, with frame id 0x0035. Then there's a delay of about 31 milliseconds before characters from a partial message are received (BE 00 FD...). The next correct message is received at 14593 milliseconds. This has frame id 0x003D, so 7 messages have been lost.

I'm pretty sure this is not a problem with this library's XIAO receiver code. It seems to be a problem with the firmware in the ADT6101P processor which is sending the messages. (Maybe the float-to-text conversion has a buffer overflow?)

The _mumanchu_ library uses a state machine to receive messages, so it recovers. The Seeed Studio library does not notice it because it's looking for the start-of-frame character and bytes outside a frame are ignored.

```
14534ms
01 29 34 00 04 0A 15 F8 00 00 B0 42 0D 
dataType = 0A15

14546ms
01 29 35 00 17 01 00 F4 68 65 61 72 74 20 72 61 74 65 20 3D 20 38 38 2E 30 30 30 30 30 30 20 84 
dataType = 0100
heart rate = 88.000000 
BE 14577ms    <- bytes outside a frame
00 14578ms
FD 14579ms
25 14580ms
BC 14582ms
06 14584ms
27 14586ms
4A 14587ms
BE 14589ms
73 14591ms

14593ms
01 29 3D 00 04 0A 14 F0 00 00 A8 41 16 
dataType = 0A14
```

-->


## Advantages of This Library

_<what about the disadvantages? - ed>_

TODO



## References

**HLK-LD6002 Tiny Frame Protocol** \
This is reproduced here in case Hi-Link moves (or removes) the document. \ 
https://muman.ch/pub/HLK-LD6002-Communication-Protocol-V1.3.pdf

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
| 2026.12.29 | 0.0.0    | Preliminary, testing in progress... |


<br/>


## Joke of the Week 

When you breathe, you respire. When you don't breathe, you expire.


