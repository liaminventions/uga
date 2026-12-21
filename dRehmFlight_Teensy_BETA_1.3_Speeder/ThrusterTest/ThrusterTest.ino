#include <Servo.h>
#include <AlfredoCRSF.h>

unsigned long channel_1_pwm;
unsigned long throttle;

byte escPin = 5;
Servo t;

// Explicitly declare your serial ports
HardwareSerial &crsfSerial = Serial1; 
AlfredoCRSF crsf;

uint32_t lastHeartbeatMs = 0;
uint32_t lastPrintMs = 0;

const int voltagePin = A2;
const float voltageDividerRatio = 3.595;
const float referenceVoltage = 5.0;

// change for teensy
const float maxAdcUnits = 1023.0; 

float cellVoltage;
float batteryVoltage;

void setup() {
  delay(3000); // Give the Pro Micro and RP1 plenty of time to boot first
  
  t.attach(escPin, 900, 2100);
  //t.writeMicroseconds(2100); 
  t.writeMicroseconds(900); 

  crsfSerial.begin(115200, SERIAL_8N1);
  while (!crsfSerial) {
    ; // Wait for hardware serial port to connect (critical for 32U4 boards)
  }

  crsf.begin(crsfSerial);
  crsf.setDeviceName("ugPROTO");

  delay(5000);
  //t.writeMicroseconds(900); 
  //delay(3000);

}

void loop() {

  crsf.update(); 

  // Send periodic heartbeats to the receiver
  if (millis() - lastHeartbeatMs > 1000) {
    lastHeartbeatMs = millis();
    crsf.sendHeartbeat();
  }   

  // Update servo if the link is active
  if (crsf.isLinkUp()) {
    channel_1_pwm = crsf.getChannel(1); // Read raw channel

    throttle = constrain(channel_1_pwm, 900, 2100);
    t.writeMicroseconds(throttle);
  }

  updateVoltage();
}

void updateVoltage() {
  int raw = analogRead(voltagePin);

  float pinVoltage = (raw * referenceVoltage) / maxAdcUnits;

  cellVoltage = pinVoltage;
  batteryVoltage = cellVoltage * voltageDividerRatio;

  static uint32_t lastTxTime = 0;
  if (millis() - lastTxTime >= 200) {
    lastTxTime = millis();
        
    // Send to your transmitter (Voltage, Current=0, Capacity=0, Remaining=0)
    sendRxBattery(batteryVoltage, 0, 0, 0);
  }
}

static void sendRxBattery(float voltage, float current, float capacity, float remaining)
{
  crsf_sensor_battery_t crsfBatt = { 0 };

  // Values are MSB first (BigEndian)
  crsfBatt.voltage = htobe16((uint16_t)(voltage * 10.0));   //Volts
  crsfBatt.current = htobe16((uint16_t)(current * 10.0));   //Amps
  crsfBatt.capacity = htobe24((uint32_t)(capacity));        //mAh (24 bit field, max 16777215mAh)
  crsfBatt.remaining = (uint8_t)(remaining);                //percent
  crsf.queuePacket(CRSF_SYNC_BYTE, CRSF_FRAMETYPE_BATTERY_SENSOR, &crsfBatt, sizeof(crsfBatt));
}
