#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <ESP32Servo.h>

// =====================================================
//                    PIN DEFINITIONS
// =====================================================

#define I2C_SDA 21
#define I2C_SCL 22

// ---------------- Servo ----------------
#define SERVO_PIN 13

// ---------------- Motor ----------------
#define MOTOR_IN1 25
#define MOTOR_IN2 26
#define MOTOR_PWM 33

// ---------------- Start Button ----------------
#define START_BUTTON 32


// =====================================================
//                    I2C DEFINITIONS
// =====================================================

#define PCA_I2C_ADDR   0x70

#define TFLUNA_I2C_ADDR 0x10
#define BNO_I2C_ADDR     0x28


// =====================================================
//              PCA9548A CHANNELS
// =====================================================

#define MUX_CH_LEFT    0
#define MUX_CH_CENTER  1
#define MUX_CH_RIGHT   2
#define MUX_CH_BNO     4


// =====================================================
//                    BNO055
// =====================================================

Adafruit_BNO055 bno(
  55,
  BNO_I2C_ADDR,
  &Wire
);


// =====================================================
//                    SERVO
// =====================================================

Servo steering;

const int SERVO_CENTER = 88;


// =====================================================
//                  SENSOR DATA
// =====================================================

volatile int distanceLeft   = 100000;
volatile int distanceCenter = 100000;
volatile int distanceRight  = 100000;

int heading = 0;


// =====================================================
//                SERIAL COMMAND DATA
// =====================================================

String input = "";

int lastSpeed     = 0;
int lastDirection = 0;
int lastSteer     = 0;


// =====================================================
//              SELECT PCA9548A CHANNEL
// =====================================================

bool selectMuxChannel(uint8_t channel)
{
  if (channel > 7)
  {
    return false;
  }

  Wire.beginTransmission(PCA_I2C_ADDR);

  Wire.write(1 << channel);

  uint8_t error = Wire.endTransmission();

  return (error == 0);
}


// =====================================================
//                  READ TF-LUNA
// =====================================================

int readTFLuna(uint8_t channel)
{
  // Select corresponding PCA9548A channel
  if (!selectMuxChannel(channel))
  {
    return 100000;
  }

  // TF-Luna I2C register 0x00
  Wire.beginTransmission(TFLUNA_I2C_ADDR);
  Wire.write(0x00);

  if (Wire.endTransmission(false) != 0)
  {
    return 100000;
  }

  // Request 9 bytes
  uint8_t received = Wire.requestFrom(
    (uint8_t)TFLUNA_I2C_ADDR,
    (uint8_t)9
  );

  if (received < 2)
  {
    return 100000;
  }

  uint8_t lowByte  = Wire.read();
  uint8_t highByte = Wire.read();

  // Clear remaining bytes
  while (Wire.available())
  {
    Wire.read();
  }

  int distance = ((int)highByte << 8) | lowByte;

  // Valid range used by your Round-2 system
  if (distance > 0 && distance <= 500)
  {
    return distance;
  }

  return 100000;
}


// =====================================================
//                UPDATE ALL TF-LUNAS
// =====================================================

void updateTFLunas()
{
  distanceLeft =
    readTFLuna(MUX_CH_LEFT);

  distanceCenter =
    readTFLuna(MUX_CH_CENTER);

  distanceRight =
    readTFLuna(MUX_CH_RIGHT);
}


// =====================================================
//                    UPDATE BNO055
// =====================================================

void updateBNO()
{
  // Select BNO channel
  if (!selectMuxChannel(MUX_CH_BNO))
  {
    return;
  }

  sensors_event_t orientationData;

  bno.getEvent(
    &orientationData,
    Adafruit_BNO055::VECTOR_EULER
  );

  heading = (int)orientationData.orientation.x;

  // Normalize heading
  if (heading > 180)
  {
    heading -= 360;
  }

  if (heading < -180)
  {
    heading += 360;
  }
}


// =====================================================
//                    STEERING
// =====================================================

void steer(int direction)
{
  /*
     Python sends steering correction.

     Example:

     steer = 0
       → servo = 88

     steer = +20
       → servo = 108

     steer = -20
       → servo = 68
  */

  int angle = SERVO_CENTER + direction;

  angle = constrain(
    angle,
    0,
    180
  );

  steering.write(angle);

  lastSteer = direction;
}


// =====================================================
//                    MOTOR
// =====================================================

void driveMotor(
  int speed,
  int direction
)
{
  speed = constrain(
    speed,
    0,
    255
  );

  if (direction == 0)
  {
    // Forward
    digitalWrite(
      MOTOR_IN1,
      HIGH
    );

    digitalWrite(
      MOTOR_IN2,
      LOW
    );
  }
  else
  {
    // Reverse
    digitalWrite(
      MOTOR_IN1,
      LOW
    );

    digitalWrite(
      MOTOR_IN2,
      HIGH
    );
  }

  analogWrite(
    MOTOR_PWM,
    speed
  );

  lastSpeed = speed;
  lastDirection = direction;
}


// =====================================================
//              SEND SENSOR DATA TO RPI
// =====================================================

void sendSensorData()
{
  /*
      IMPORTANT:

      Python expects:

      heading,left,center,right

      Example:

      82,145,120,160
  */

  Serial.print(heading);
  Serial.print(",");

  Serial.print(distanceLeft);
  Serial.print(",");

  Serial.print(distanceCenter);
  Serial.print(",");

  Serial.println(distanceRight);
}


// =====================================================
//                    WAIT FOR OK
// =====================================================

void waitForOK()
{
  bool okReceived = false;

  String inputOK = "";

  while (!okReceived)
  {
    Serial.println("OK");

    delay(500);

    while (Serial.available())
    {
      char c = Serial.read();

      if (c == '\n')
      {
        inputOK.trim();

        if (inputOK.equalsIgnoreCase("OK"))
        {
          okReceived = true;

          break;
        }

        inputOK = "";
      }
      else if (c != '\r')
      {
        inputOK += c;
      }
    }
  }
}


// =====================================================
//                PROCESS RPI COMMAND
// =====================================================

void processCommand(
  String command
)
{
  command.trim();

  if (command.length() == 0)
  {
    return;
  }

  /*
      Python sends:

      speed,direction,steer

      Example:

      150,0,20
  */

  int parts[3] = {
    0,
    0,
    0
  };

  int index = 0;

  char buffer[100];

  command.toCharArray(
    buffer,
    sizeof(buffer)
  );

  char *token = strtok(
    buffer,
    ","
  );

  while (
    token != NULL &&
    index < 3
  )
  {
    parts[index] =
      atoi(token);

    index++;

    token = strtok(
      NULL,
      ","
    );
  }

  // Invalid command
  if (index < 3)
  {
    return;
  }

  int speed =
    parts[0];

  int direction =
    parts[1];

  int steerRaw =
    parts[2];

  // Execute command
  driveMotor(
    speed,
    direction
  );

  steer(
    steerRaw
  );
}


// =====================================================
//                        SETUP
// =====================================================

void setup()
{
  // -----------------------------
  // Serial USB
  // -----------------------------

  Serial.begin(115200);

  delay(500);


  // -----------------------------
  // I2C
  // -----------------------------

  Wire.begin(
    I2C_SDA,
    I2C_SCL
  );

  // PCA9548A / sensor bus speed
  Wire.setClock(400000);


  // -----------------------------
  // Motor pins
  // -----------------------------

  pinMode(
    MOTOR_IN1,
    OUTPUT
  );

  pinMode(
    MOTOR_IN2,
    OUTPUT
  );

  pinMode(
    MOTOR_PWM,
    OUTPUT
  );


  // -----------------------------
  // Start button
  // -----------------------------

  pinMode(
    START_BUTTON,
    INPUT_PULLUP
  );


  // -----------------------------
  // Servo
  // -----------------------------

  steering.setPeriodHertz(50);

  steering.attach(
    SERVO_PIN,
    500,
    2400
  );

  steering.write(
    SERVO_CENTER
  );


  // -----------------------------
  // Stop motor initially
  // -----------------------------

  digitalWrite(
    MOTOR_IN1,
    LOW
  );

  digitalWrite(
    MOTOR_IN2,
    LOW
  );

  analogWrite(
    MOTOR_PWM,
    0
  );


  // -----------------------------
  // Select BNO channel
  // -----------------------------

  if (!selectMuxChannel(MUX_CH_BNO))
  {
    Serial.println(
      "ERROR: PCA9548A BNO CHANNEL"
    );

    while (1)
    {
      delay(100);
    }
  }


  // -----------------------------
  // Initialize BNO055
  // -----------------------------

  if (!bno.begin())
  {
    Serial.println(
      "ERROR: BNO055 NOT FOUND"
    );

    while (1)
    {
      delay(100);
    }
  }

  delay(1000);

  bno.setExtCrystalUse(true);


  // -----------------------------
  // Initial steering
  // -----------------------------

  steer(0);


  // -----------------------------
  // Initialization message
  // -----------------------------

  Serial.println(
    "DEBUG: INITIALIZED"
  );


  // =================================================
  //              START BUTTON
  // =================================================

  bool flag = true;

  while (flag)
  {
    if (digitalRead(START_BUTTON) == LOW)
    {
      Serial.println(
        "DEBUG: BUTTON CLICK"
      );

      unsigned long startTime =
        millis();

      while (
        digitalRead(START_BUTTON) == LOW
      )
      {
        if (
          millis() - startTime >= 2000
        )
        {
          Serial.println(
            "Button held for 2 seconds. Continuing..."
          );

          flag = false;

          break;
        }
      }
    }
  }


  // =================================================
  //                    HANDSHAKE
  // =================================================

  Serial.println(
    "Waiting for ok"
  );

  waitForOK();

  Serial.println(
    "Handshake Complete"
  );
}


// =====================================================
//                       LOOP
// =====================================================

void loop()
{
  // =================================================
  // Read sensors
  // =================================================

  updateTFLunas();

  updateBNO();


  // =================================================
  // Send sensor data to Raspberry Pi
  // =================================================

  sendSensorData();


  // =================================================
  // Receive command from Raspberry Pi
  // =================================================

  while (Serial.available())
  {
    char c = Serial.read();

    if (c == '\n')
    {
      input.trim();

      processCommand(
        input
      );

      input = "";
    }
    else if (c != '\r')
    {
      input += c;
    }
  }


  // =================================================
  // Loop timing
  // =================================================

  delay(20);
}