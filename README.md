# Arduino Library for Seeed Studio MR60BHA2 60GHz mmWave Kit (HLK-LD6002)

_** WORK IN PROGRESS ** \
Subject to change without noticing_

<br/>

The Seeed Studio MR60BHA2 is a boxed sensor module containing an Andar ADTM6101PJDM41P02 mmWave board (a Hi-Link HLK-LD6002 60GHz mmWave sensor with an Andar ADT6101P co-processor), a WS2812 RGB LED, a BH1750 ambient light sensor (I2C) and a nice Seeed Studio XIAO ESP32-C6 microcontroller.

<img height="300" alt="Seeed Studio MR60BHA2" src="https://github.com/mumanchu/mumanchu/blob/main/assets/mr60bha2/mr60bha2-small.jpg" />

This is an alternative library to the official 'Seeed mmWave Library'. It also contains a _mumanchu_ class for the BH1750 ambient light sensor, and uses the ESP32's built-in _Remote Control Transmitter_ (RMT) for the RGB LED.

The code runs on the XIAO ESP32-C6. It processes the serial messages from the ADT6101P, reads the BH1750 and controls the RGB LED.

A simple UART serial protocol communicates with the mmWave board, called the "Tiny Frame" protocol. Its messages are not fully described in the document provided by Seeed Studio, so here is a link to the full protocol document from Hi-Link: \
https://muman.ch/pub/HLK-LD6002-Communication-Protocol-V1.3.pdf

The example sketch outputs Serial Monitor messages via the XIAO board's USB-C CDC serial port. You will need to open the sensor's box to access the XIAO's USB-C connector. The box easy to open without a tool, put a fingernail in the gap and (gently) pull the two halves apart by hand.

> [!NOTE]
> The USB-C connector you can see when the box is closed is _only_ for suppling the 5V power for the module. It cannot be used for serial communications :-(

WiFi and Bluetooth communications ~~will be~~ could be added, but it's probably not worth the effort. A C# .NET class for a Windows app to handle USB CDC messages from an MR60BHA2 containing the XIAO gateway is available on request.

Full details of the kit can be found in the Seeed Studio Wiki: \
https://wiki.seeedstudio.com/getting_started_with_mr60bha2_mmwave_kit

My board contained the latest Seeed Studio firwmare version, 1.6.12 (from 2025). So I did not need to update the firmware. See "Firmware Update?" below.


## Number of Targets

The MR60BHA2 can simultaneously track up to 3 targets within a 6 metre range. 

* When the radar detects reflections (point clouds) and groups them into up to three individual targets, it assigns each group a `clusterId`. This ID remains the same across consecutive data frames (in target report frames like 0x0A04) so your ~~laser weapon~~ code can track the same person as they move around the room.
* Target Position and Presence for up to 3 people: The sensor reports X/Y coordinates, speed and presence for up to 3 targets up to 6 metres away.
* Vital Signs (1 person only): Heart rate and breathing detection only works within 1.5 metres, for a single sedentary person. The sensor cannot separate vital signs for multiple people. It outputs one global reading for whoever is closest. It will not work reliably if the bed contains two or more people.


## Grove Connector

The Grove connector is not used by this library example. Program it according to your application.

Pins 1 and 2 can be used as I2C, UART or general-purpose GPIO pins. These are connected to XIAO ESP32-C6 pins D0 and D10.

Pins 3 and 4 are for powering the peripheral, VCC 5V and GND.

| Pin | Wire Color | I2C    | Digital/Analog GPIO   | UART |
|:----|:----       |:----   |:----                  |:---- |
| 1   | Yellow     | SCL    | D0/A0 (or PWM/signal) | RXD  |
| 2   | White      | SDA    | D10                   | TXD  |
| 3   | Red        | VCC 5V | VCC 5V                | VCC 5V |
| 4   | Black      | GND    | GND                   | GND  |

> [!CAUTION]
> **Grove connector VCC pin 3 is connected to 5V. Do NOT use it for 3.3V devices!**


## Firmware Update?

It's been a long time since firmware V1.16.12 was released in 2025. Many are saying this version still has nasty problems with the breathing and heart rate monitoring algorithms. These algorithms are not open source.

This is what they are saying on the Seeed Studio Forum: \
https://forum.seeedstudio.com/t/mr60bha2-is-firmware-development-still-active-serious-bugs-remain-in-v1-6-12/295780/3

The last post on the MR60BHA2 Wiki regarding the next firmware release was made on Nov 5 2025, "Thank you for your feedback and support! We’ll keep working to make it better in future updates." But there has been no "future update" yet.

The mmWave board used by Seeed Studio is actually an _Andar ADTM6101PJDM41P02 Single-chip 1-patch evaluation board_ (see links in References below). I suspect the firmware for this board is developed by Andar, which means Seeed Studio is not able to release a firmware update themselves. Are they are enslaved to Andar? Andar is very cagey about its proprietary algorithms - they would not let me have the documentation about their ADT6101P chip.

Andar may be more helpful if you want to use their module in a large scale commercial product. If not, they are not interested. Maybe even Seeed Studio does not sell enough of them to be of interest to Andar.

Seeed Studio does say, "We currently offer tailored development services exclusively to customers with bulk purchasing requirements for specific feature needs. If your research project involves a volume procurement plan, we'd be happy to discuss your specific requirements." Is it Andar (not Seeed Studio) that offers these "tailored development services"?


## Class Reference

Below is an overview of the `MR60BHA2mmWave` class properties and methods. See the comments in the [source code](./src/MR60BHA2mmWave.h) for full details of the methods.

As usual, the C++ code is in a single include file, `MR60BHA2mmWave.h`. If you need to access the class from more than one source file, separate this file into `.h` and `.cpp` files.

The Arduino architecture means you don't have to `#include` all the C++ include files like `stdlib.h`, `stream.h` etc. But you may have to include these if you are using the class in a different environment.

For custom message handling, you can create a derived class and override `processMessage()`.

```cpp
class MR60BHA2mmWave
{
public:
    // Use 1-byte structure member packing to optimize memory use
    #pragma pack(push)
    #pragma pack(1)

    // Target and point cloud data
    struct TargetData {
        float x;            // metres
        float y;            // metres
        long dopIdx;        // index (doppler index)
        long clusterId;     // identifies the target (person) being tracked
    };
    #define MR60BHA2_MAXTARGETS 3    // up to 3 targets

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

protected:
    // override this to process messages yourself
    virtual bool processMessage();
};
```

There's a separate class for the BH1750 I2C light sensor...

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

The example sketch outputs logging data via the XIAO's USB CDC serial port `Serial`, so you must open the sensor box to access the XIAO's USB-C connector. The box easy to open without a tool, put a fingernail in the gap and (gently) pull the two halves apart by hand.

The mmWave board uses `Serial0`.

`loop()` contains two simple schedulers. The first controls the RGB LED and sequences the LED colors every 200ms. The second reads and displays the LUX value every 2 seconds.

The mmWave board is polled as fast as possible with `mmWave.receiveMessage()`. This uses a simple state machine to receive each message. When a valid message is received, it is processed and the `properties` structure is updated. If you want to do custom message processing, you can override `MR60BHA2mmWave::processMessage()` in a derived class (or just edit the library code ;-)

`processmmWaveProperties()` is called whenever a new message is received. This contains your custom code to process changed property values according to your application.

The sensor board sends messages very fast (maybe _too fast_) and it easy to miss them. The `properties.lostFrames` value can be used to check for lost messages. If this count increments, it means that `receiveMessage()` is not being called fast enough, another `loop()` process is taking too long, or communications errors have occurred (checksum, parity errors, etc).

In critical applications, the `properties.lastMsgTimestamp` value could be used to check that the sensor board is still sending messages. 

<!-- ### Handling property changes -->


## Seeed Studio GUI Visualization Application for Windows

A Windows application can be downloaded from the Seeed Stdio Wiki (MR60BHA2 GUI Software: Seeed_Studio_mmWave_Sensor_MR60BHA2_GUI.zip) for visualizing mmWave data. 

It requires a "pass through" gateway program in the XIAO. The gateway receives characters from the Windows application and sends them to the ADT6161P co-processor, and receives characters from the ADT6161P and sends them to the Windows application. The Windows application implements the Tiny Frame protocol, and thinks it is talking directly to the Andar sensor board.

This seems to be the same GUI application that's described in the HLK-LD6002 User Manual, but showing the "Seeed Studio" logo instead of "Hi-Link". 

<img height="300" alt="MR60BHA2 App" src="https://github.com/mumanchu/mumanchu/blob/main/assets/mr60bha2/mr60bha2-app.png" />

The application is mysteriously called `new-gui-clean.exe`. (As usual, it is not signed and has no author or company details in the Properties.)

Before running the GUI application, load this enormous gateway sketch into the XIAO...

```cpp
void setup() 
{
    Serial.begin(115200);   // XIAO USB-C CDC port
    Serial0.begin(115200);  // serial port for the mmWave board
}

void loop() 
{
    while (Serial.available())
        Serial0.write((byte)Serial.read());
    while (Serial0.available())
        Serial.write((byte)Serial0.read());
}
```


## Text Sent After Reset

When the Andar ADTM6101PJDM41P02 module starts up, or the Seeed Studio board's RST button is pressed, the ADT6101P sends some ASCII text. 

This is ignored by the library, but it's interesting. The last line implies that the firmware was written by Andar.

```
*********************************************************
**************Location: jump code!***********************
**************Version:3.0.0!*****************************
*********************************************************
[JUMP CODE] code Length0: 1fb8 code Length1: 1fb8 code exsit: 005a, code address: 00000000
[JUMP CODE] Success jump to boot!
init sp: 20027000, reset handler: 20008bd1
*********************************************************
**************Location: boot area!***********************
**************Version:3.0.0******************************
*********************************************************
[Boot Area] isUpdateFg = 0x2, updateAppxFg: 0x4, loadFg: 0x2, factoryFg:0xff
[Boot Area] Flash read done.
init sp: 20007218, reset handler: 000080d1

Andar ADT6101P people counting V1.6.12 
```

## Advantages of This Library

* ur
* um
* yeah
* i mean...
* hmmm

_<what about the disadvantages? - ed>_


## References

**HLK-LD6002 Tiny Frame Protocol V1.3 2025-06-07** \
Reproduced here in case Hi-Link moves (or removes) the documents. \
https://muman.ch/pub/HLK-LD6002-Communication-Protocol-V1.3.pdf

**HLK-LD6002 User Manual V1.1** \
https://muman.ch/pub/HLK-LD6002-User-Manual-V1.1.pdf
https://files.seeedstudio.com/wiki/mmwave-for-xiao/mr60/datasheet/MR60BHA2_Breathing_and_Heartbeat_Module.pdf

**Hi-Link Product Page for HLK-LD6002** \
with Download Files section \
https://www.hlktech.net/index.php?id=1180

**Seeed Studio Wiki** \
https://wiki.seeedstudio.com/getting_started_with_mr60bha2_mmwave_kit/

**Schematic** \
https://files.seeedstudio.com/wiki/mmwave-for-xiao/mr60/sch/mmWave_Sensor_SCH_V1.0.pdf

**Seeed mmWave Library for the MR60BHA2** \
https://github.com/Seeed-Projects/Seeed-mmWave-library

**XIAO ESP32-C6** \
https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/

**Andar ADTM6101PJDM41P02 Board** \
https://www.andartechs.com/en-us/products/adtm6101pjdm41p02 \
https://www.andartechs.com/en-us/applications/adtm6101pjdm41p02-respiration-heart-rate-monitoring

**MR60BHA2 Radar Console** \
For advanced analysis, check out these browser-based packages \
https://github.com/pit711/mr60bha2-radar-console \
https://github.com/akkauppi/mr60bha2-internals


## Revision History

| Date       | Version  | Notes      |
|:---------- |:---------| :--------- |
| 2027.01.02 | 0.0.1    | Correction to getTargetData() |
| 2026.12.31 | 0.0.0    | Preliminary, testing in progress... |


<br/>


## Joke of the Week 

When you breathe, you respire. When you don't breathe, you expire.


