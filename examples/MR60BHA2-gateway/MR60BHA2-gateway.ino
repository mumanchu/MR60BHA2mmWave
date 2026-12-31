/////////////////////////////////////////////////////////////////////
// Gateway program for Seeed Studio MR60BHA2 XIAO
// when using the GUI software downloaded from the Wiki,
// Seeed_Studio_mmWave_Sensor_MR60BHA2_GUI.zip

void setup() 
{
	Serial.begin(115200);		// XIAO USB-C CDC port
	Serial0.begin(115200);		// serial port for the mmWave board
}

void loop() 
{
	while (Serial.available())
		Serial0.write((byte)Serial.read());
	while (Serial0.available())
		Serial.write((byte)Serial0.read());
}
