/*# ESP32-S3 Telemetry Node V2.2.1

## Features

✅ BMP280 (0x76)
✅ BNO086 (0x4B)
✅ OLED SSD1306 (0x3C)
✅ RGB Status LED GPIO48
✅ WiFi Connection
✅ WiFi Auto Reconnect
✅ Packet Counter
✅ Mission Timer
✅ OLED Auto Page Rotation
✅ Web Server
✅ JSON API `/data`
✅ Root Web Page `/`

---

## Required Libraries

```text
WiFi
WebServer
ArduinoJson
Adafruit GFX
Adafruit SSD1306
Adafruit BMP280
SparkFun BNO08x Cortex Based IMU
Adafruit NeoPixel
```

---

## Complete Code

```cpp
*/
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_BMP280.h>

#include <SparkFun_BNO08x_Arduino_Library.h>
#include <Adafruit_NeoPixel.h>

#include <math.h>

#define SDA_PIN 8
#define SCL_PIN 9

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

#define BNO_ADDR 0x4B
#define SEA_LEVEL_HPA 1013.25

#define RGB_PIN 48
#define NUMPIXELS 1

const char* ssid = "ipr";
const char* password = "12345678";

Adafruit_SSD1306 oled(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  -1
);

Adafruit_BMP280 bmp;
BNO08x imu;

Adafruit_NeoPixel pixel(
  NUMPIXELS,
  RGB_PIN,
  NEO_GRB + NEO_KHZ800
);

WebServer server(80);

// Environmental
float temperature = 0;
float pressure = 0;
float altitude = 0;

// Orientation
float pitch = 0;
float roll  = 0;
float yaw   = 0;

// Quaternion
float qw = 1;
float qx = 0;
float qy = 0;
float qz = 0;

// Gyroscope
float gx = 0;
float gy = 0;
float gz = 0;

// Accelerometer
float ax = 0;
float ay = 0;
float az = 0;

bool wifiConnected = false;
bool bmpOK = false;
bool imuOK = false;

unsigned long packetCounter = 0;
unsigned long bootTime = 0;

unsigned long pageTimer = 0;
unsigned long serialTimer = 0;
unsigned long wifiTimer = 0;

uint8_t currentPage = 0;

void setRGB(uint8_t r, uint8_t g, uint8_t b)
{
  pixel.setPixelColor(
    0,
    pixel.Color(r, g, b)
  );

  pixel.show();
}

void connectWiFi()
{
  Serial.println("Connecting WiFi...");

  setRGB(255,255,0);

  WiFi.begin(
    ssid,
    password
  );

  unsigned long start = millis();

  while(
    WiFi.status() != WL_CONNECTED &&
    millis() - start < 15000
  )
  {
    delay(500);
    Serial.print(".");
  }

  if(WiFi.status() == WL_CONNECTED)
  {
    wifiConnected = true;

    Serial.println();
    Serial.println("WiFi Connected");

    Serial.print("IP Address: ");
    Serial.println(
      WiFi.localIP()
    );

    setRGB(0,0,255);
  }
  else
  {
    wifiConnected = false;

    Serial.println();
    Serial.println("WiFi Failed");

    setRGB(255,0,0);
  }
}

void checkWiFi()
{
  if(
    millis() - wifiTimer <
    10000
  )
    return;

  wifiTimer = millis();

  if(
    WiFi.status() !=
    WL_CONNECTED
  )
  {
    wifiConnected = false;

    connectWiFi();
  }
  else
  {
    wifiConnected = true;
  }
}

void handleRoot()
{
  Serial.println(
    "ROOT REQUEST"
  );

  String html =
  "<html>"
  "<head>"
  "<title>ESP32 Telemetry</title>"
  "</head>"
  "<body>"
  "<h1>ESP32 Telemetry Running</h1>"
  "<h3>Server Working</h3>"
  "<a href='/data'>View JSON</a>"
  "</body>"
  "</html>";

  server.send(
    200,
    "text/html",
    html
  );
}

void handleData()
{
  StaticJsonDocument<1024> doc;

  doc["temperature"] = temperature;
  doc["pressure"] = pressure;
  doc["altitude"] = altitude;

  doc["pitch"] = pitch;
  doc["roll"] = roll;
  doc["yaw"] = yaw;

  doc["ax"] = ax;
  doc["ay"] = ay;
  doc["az"] = az;

  doc["gx"] = gx;
  doc["gy"] = gy;
  doc["gz"] = gz;

  doc["qw"] = qw;
  doc["qx"] = qx;
  doc["qy"] = qy;
  doc["qz"] = qz;

  doc["packet"] = packetCounter;

  doc["uptime"] =
    (millis() - bootTime) / 1000;

  doc["wifi"] = wifiConnected;
  doc["bmp"] = bmpOK;
  doc["imu"] = imuOK;

  String json;

  serializeJson(
    doc,
    json
  );

  server.sendHeader(
    "Access-Control-Allow-Origin",
    "*"
  );

  server.send(
    200,
    "application/json",
    json
  );
}

void quatToEuler(
  float w,
  float x,
  float y,
  float z,
  float &pitch,
  float &roll,
  float &yaw
)
{
  float sinr =
    2.0f*(w*x+y*z);

  float cosr =
    1.0f -
    2.0f*(x*x+y*y);

  roll =
    atan2f(
      sinr,
      cosr
    ) *
    180.0f/M_PI;

  float sinp =
    2.0f*(w*y-z*x);

  if(
    fabsf(sinp) >= 1.0f
  )
  {
    pitch =
      copysignf(
        90.0f,
        sinp
      );
  }
  else
  {
    pitch =
      asinf(sinp) *
      180.0f/M_PI;
  }

  float siny =
    2.0f*(w*z+x*y);

  float cosy =
    1.0f -
    2.0f*(y*y+z*z);

  yaw =
    atan2f(
      siny,
      cosy
    ) *
    180.0f/M_PI;
}

void setup()
{
  Serial.begin(115200);

  delay(2000);

  Wire.begin(
    SDA_PIN,
    SCL_PIN
  );

  pixel.begin();
  pixel.clear();
  pixel.show();

  setRGB(255,0,0);

  Serial.println();
  Serial.println(
    "Starting Telemetry V2.2.1"
  );

  if(
    !oled.begin(
      SSD1306_SWITCHCAPVCC,
      0x3C
    )
  )
  {
    Serial.println(
      "OLED FAILED"
    );

    while(1);
  }

  Serial.println(
    "OLED OK"
  );

  bmpOK =
    bmp.begin(0x76);

  if(!bmpOK)
  {
    Serial.println(
      "BMP FAILED"
    );

    while(1);
  }

  Serial.println(
    "BMP OK"
  );

  imuOK =
    imu.begin(
      BNO_ADDR,
      Wire
    );

  if(!imuOK)
  {
    Serial.println(
      "BNO FAILED"
    );

    while(1);
  }

  Serial.println(
    "BNO OK"
  );

  imu.enableRotationVector(50);
  imu.enableGyro(50);
  imu.enableAccelerometer(50);

  Serial.println(
    "Reports Enabled"
  );

  bootTime = millis();

  oled.clearDisplay();
  oled.setCursor(10,25);
  oled.setTextSize(1);
  oled.setTextColor(WHITE);
  oled.println("SYSTEM READY");
  oled.display();

  delay(1500);

  connectWiFi();

  server.on(
    "/",
    handleRoot
  );

  server.on(
    "/data",
    handleData
  );

  server.begin();

  Serial.println(
    "WEB SERVER STARTED"
  );

  Serial.println(
    "SETUP COMPLETE"
  );
}

void loop()
{
  server.handleClient();

  temperature =
    bmp.readTemperature();

  pressure =
    bmp.readPressure()/100.0f;

  altitude =
    bmp.readAltitude(
      SEA_LEVEL_HPA
    );

  if(imu.wasReset())
  {
    imu.enableRotationVector(50);
    imu.enableGyro(50);
    imu.enableAccelerometer(50);
  }

  while(
    imu.getSensorEvent()
  )
  {
    switch(
      imu.getSensorEventID()
    )
    {
      case SENSOR_REPORTID_ROTATION_VECTOR:

        qw = imu.getQuatReal();
        qx = imu.getQuatI();
        qy = imu.getQuatJ();
        qz = imu.getQuatK();

        quatToEuler(
          qw,qx,qy,qz,
          pitch,
          roll,
          yaw
        );

        break;

      case SENSOR_REPORTID_GYROSCOPE_CALIBRATED:

        gx = imu.getGyroX();
        gy = imu.getGyroY();
        gz = imu.getGyroZ();

        break;

      case SENSOR_REPORTID_ACCELEROMETER:

        ax = imu.getAccelX();
        ay = imu.getAccelY();
        az = imu.getAccelZ();

        break;
    }
  }

  checkWiFi();

  if(
    millis()-pageTimer > 3000
  )
  {
    currentPage++;

    if(currentPage > 4)
      currentPage = 0;

    pageTimer = millis();
  }

  if(
    millis()-serialTimer > 1000
  )
  {
    serialTimer = millis();

    packetCounter++;

    Serial.println("--------------------------------");

    Serial.printf(
      "PKT:%lu\n",
      packetCounter
    );

    Serial.printf(
      "T:%.1fC P:%.1fhPa ALT:%.1fm\n",
      temperature,
      pressure,
      altitude
    );

    Serial.printf(
      "Pitch:%.1f Roll:%.1f Yaw:%.1f\n",
      pitch,
      roll,
      yaw
    );

    Serial.printf(
      "WiFi:%s\n",
      wifiConnected ?
      "CONNECTED" :
      "DISCONNECTED"
    );
  }
// ============================
// OLED PAGE DISPLAY
// ============================

oled.clearDisplay();
oled.setTextSize(1);
oled.setTextColor(WHITE);

switch(currentPage)
{
  case 0:

    oled.setCursor(0,0);
    oled.println("ENVIRONMENT");

    oled.setCursor(0,18);
    oled.printf("Temp: %.1fC", temperature);

    oled.setCursor(0,34);
    oled.printf("Pres: %.0f hPa", pressure);

    oled.setCursor(0,50);
    oled.printf("Alt : %.0f m", altitude);

    break;

  case 1:

    oled.setCursor(0,0);
    oled.println("ORIENTATION");

    oled.setCursor(0,18);
    oled.printf("Pitch: %.1f", pitch);

    oled.setCursor(0,34);
    oled.printf("Roll : %.1f", roll);

    oled.setCursor(0,50);
    oled.printf("Yaw  : %.1f", yaw);

    break;

  case 2:

    oled.setCursor(0,0);
    oled.println("ACCELEROMETER");

    oled.setCursor(0,18);
    oled.printf("Ax: %.2f", ax);

    oled.setCursor(0,34);
    oled.printf("Ay: %.2f", ay);

    oled.setCursor(0,50);
    oled.printf("Az: %.2f", az);

    break;

  case 3:

    oled.setCursor(0,0);
    oled.println("GYROSCOPE");

    oled.setCursor(0,18);
    oled.printf("Gx: %.2f", gx);

    oled.setCursor(0,34);
    oled.printf("Gy: %.2f", gy);

    oled.setCursor(0,50);
    oled.printf("Gz: %.2f", gz);

    break;

  case 4:

    oled.setCursor(0,0);
    oled.println("SYSTEM");

    oled.setCursor(0,16);
    oled.print("WiFi: ");

    if(wifiConnected)
      oled.println("OK");
    else
      oled.println("FAIL");

    oled.setCursor(0,32);
    oled.printf("PKT:%lu",
      packetCounter);

    oled.setCursor(0,48);
    oled.printf("UP:%lus",
      (millis()-bootTime)/1000);

    break;
}

oled.display();

  delay(50);

}
/*

---

### After Upload

Look for:

```text
WEB SERVER STARTED
SETUP COMPLETE
```

Then open:

```text
http://192.168.137.226
```

and

```text
http://192.168.137.226/data
```

If it still refuses, send me the first 30 lines printed after boot, especially the setup messages. That will tell us exactly where it's stopping. 🚀
*/
