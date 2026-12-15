#include <EPMC_I2C_Client.h>

uint8_t i2c_address = 0x55; // set this address to the same address you have during setup via the GUI app
EPMC_I2C_Client epmc(i2c_address);

void setup()
{
  // setup serial communication to print result on serial minitor
  Serial.begin(115200);

  // start i2c communication
  Wire.begin();
  bool connect_success = epmc.begin(); // takes about 3 to 4 secs to connect
  if (!connect_success) {
    Serial.println("could not connect to EPMC. maybe check the i2c address");
    while(true);
  }
  delay(100);
  epmc.writePWM(0, 0);

  int cmd_vel_timeout = 10000; // 0 to deactivate.
  epmc.setCmdTimeout(cmd_vel_timeout); // set motor command velocity timeout
  cmd_vel_timeout = epmc.getCmdTimeout(); // get the stored command velocity timeout
  Serial.print("motor command vel timeout in ms: ");
  Serial.println(cmd_vel_timeout);

}

void loop()
{
  delay(3000);
  epmc.writePWM(100, 100);
  delay(5000);
  epmc.writePWM(0, 0);

  // float pos0, pos1, vel0, vel1;
  // epmc.readData(pos0, pos1, vel0, vel1);
  // Serial.print(pos0);
}