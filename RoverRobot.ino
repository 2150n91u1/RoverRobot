#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    #include "Wire.h"
#endif

MPU6050 mpu;

#define analogPinForRV    A1   //Wind Sensor
#define analogPinForTMP   A0   //Wind Sensor

#define ENA_m1 4        // Enable/speed motor Front Right 
#define ENB_m1 3        // Enable/speed motor Back Right
#define ENA_m2 6        // Enable/speed motor Back Left
#define ENB_m2 5        // Enable/speed motor Front Left

#define IN_11  44       // L298N #2 in 1 motor Front Right //Backward
#define IN_12  42       // L298N #2 in 2 motor Front Right //Forward
#define IN_13  45       // L298N #2 in 3 motor Back Right  //Backward
#define IN_14  43       // L298N #2 in 4 motor Back Right //Forward

#define IN_21  40       // L298N #1 in 1 motor Back Left //Forward
#define IN_22  39       // L298N #1 in 2 motor Back Left //Backward
#define IN_23  41       // L298N #1 in 3 motor Front Left //Forward
#define IN_24  38       // L298N #1 in 4 motor Front Left //Backward

#define IRsensorB A2
#define IRsensorF A4
#define IRsensorR A5
#define IRsensorL A3

#define OUTPUT_READABLE_YAWPITCHROLL
#define INTERRUPT_PIN 2  // use pin 2 on Arduino Uno & most boards

int speedCarLF = 102; 
int speedCarRF = 116; 
int speedCarRB = 106;
int speedCarLB = 98; 

const float zeroWindAdjustment =  .2;   // negative numbers yield smaller wind speeds and vice versa.  //Wind Sensor
int TMP_Therm_ADunits;                  //temp termistor value from Wind Sensor
float RV_Wind_ADunits;                  //RV output from Wind Sensor 
float RV_Wind_Volts;                    //Wind Sensor
unsigned long lastMillis;               //Wind Sensor
int TempCtimes100;                      //Wind Sensor
float zeroWind_ADunits;                 //Wind Sensor
float zeroWind_volts;                   //Wind Sensor
float WindSpeed_MPH;                    //Wind Sensor

int LDRRawValue = 0;                                                        //LDR Sensor
int LDRValue = 0;                                                           //LDR Sensor
float LDRPercentage, resistorVoltage=0.00, vout=0.00, R=0.00, lux=0.00;     //LDR Sensor

float power = 0;       //Current Sensor
float powerold = 0;    //Current Sensor
float powernew = 0;    //Current Sensor

bool blinkState = false;
int test=0;

bool dmpReady = false;  // set true if DMP init was successful
uint8_t mpuIntStatus;   // holds actual interrupt status byte from MPU
uint8_t devStatus;      // return status after each device operation (0 = success, !0 = error)
uint16_t packetSize;    // expected DMP packet size (default is 42 bytes)
uint16_t fifoCount;     // count of all bytes currently in FIFO
uint8_t fifoBuffer[64]; // FIFO storage buffer

Quaternion q;           // [w, x, y, z]         quaternion container
VectorInt16 aa;         // [x, y, z]            accel sensor measurements
VectorInt16 aaReal;     // [x, y, z]            gravity-free accel sensor measurements
VectorInt16 aaWorld;    // [x, y, z]            world-frame accel sensor measurements
VectorFloat gravity;    // [x, y, z]            gravity vector
float euler[3];         // [psi, theta, phi]    Euler angle container
float ypr[3];           // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector

uint8_t teapotPacket[14] = { '$', 0x02, 0,0, 0,0, 0,0, 0,0, 0x00, 0x00, '\r', '\n' };

volatile bool mpuInterrupt = false;     // indicates whether MPU interrupt pin has gone high

void dmpDataReady() {
    mpuInterrupt = true;
}

void setup() 
{
  pinMode(ENA_m1, OUTPUT);
  pinMode(ENB_m1, OUTPUT);
  pinMode(ENA_m2, OUTPUT);
  pinMode(ENB_m2, OUTPUT);
  
  pinMode(IN_11, OUTPUT);
  pinMode(IN_12, OUTPUT);
  pinMode(IN_13, OUTPUT);
  pinMode(IN_14, OUTPUT);
    
  pinMode(IN_21, OUTPUT);
  pinMode(IN_22, OUTPUT);
  pinMode(IN_23, OUTPUT);
  pinMode(IN_24, OUTPUT);

  #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
      Wire.begin();
      Wire.setClock(400000); // 400kHz I2C clock. Comment this line if having compilation difficulties
  #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
      Fastwire::setup(400, true);
  #endif

  Serial.begin(9600);
  while (!Serial); // wait for Leonardo enumeration, others continue immediately

  Serial.println(F("Initializing I2C devices..."));
  mpu.initialize();
  pinMode(INTERRUPT_PIN, INPUT);
  pinMode(28,OUTPUT);
  // verify connection
  Serial.println(F("Testing device connections..."));
  Serial.println(mpu.testConnection() ? F("MPU6050 connection successful") : F("MPU6050 connection failed"));

  // wait for ready
  Serial.println("Starting in 3sec");
  delay(3000);
  Serial.println("Start");
  // load and configure the DMP
  Serial.println(F("Initializing DMP..."));
  devStatus = mpu.dmpInitialize();

  // supply your own gyro offsets here, scaled for min sensitivity
  mpu.setXGyroOffset(220);
  mpu.setYGyroOffset(76);
  mpu.setZGyroOffset(-85);
  mpu.setZAccelOffset(1788); // 1688 factory default for my test chip

  // make sure it worked (returns 0 if so)
  if (devStatus == 0) {
      // Calibration Time: generate offsets and calibrate our MPU6050
      mpu.CalibrateAccel(6);
      mpu.CalibrateGyro(6);
      mpu.PrintActiveOffsets();
      // turn on the DMP, now that it's ready
      Serial.println(F("Enabling DMP..."));
      mpu.setDMPEnabled(true);

      // enable Arduino interrupt detection
      Serial.print(F("Enabling interrupt detection (Arduino external interrupt "));
      Serial.print(digitalPinToInterrupt(INTERRUPT_PIN));
      Serial.println(F(")..."));
      attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
      mpuIntStatus = mpu.getIntStatus();

      // set our DMP Ready flag so the main loop() function knows it's okay to use it
      Serial.println(F("DMP ready! Waiting for first interrupt..."));
      digitalWrite(29,HIGH);
      dmpReady = true;

      // get expected DMP packet size for later comparison
      packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
      // ERROR!
      // 1 = initial memory load failed
      // 2 = DMP configuration updates failed
      // (if it's going to break, usually the code will be 1)
      Serial.print(F("DMP Initialization failed (code "));
      Serial.print(devStatus);
      Serial.println(F(")"));
  }
}

void front(){
  digitalWrite(IN_11, LOW); 
  digitalWrite(IN_12, HIGH);
  analogWrite(ENA_m1, speedCarRF);

  digitalWrite(IN_13, LOW); 
  digitalWrite(IN_14, HIGH); 
  analogWrite(ENB_m1, speedCarRB);
 
  digitalWrite(IN_21, HIGH); 
  digitalWrite(IN_22, LOW); 
  analogWrite(ENA_m2, speedCarLB);

  digitalWrite(IN_23, HIGH); 
  digitalWrite(IN_24, LOW);
  analogWrite(ENB_m2, speedCarLF);
}

void back(){
  digitalWrite(IN_11, HIGH); 
  digitalWrite(IN_12, LOW); 
  analogWrite(ENA_m1, speedCarRF);
    
  digitalWrite(IN_13, HIGH); 
  digitalWrite(IN_14, LOW); 
  analogWrite(ENB_m1, speedCarRB);

  digitalWrite(IN_21, LOW); 
  digitalWrite(IN_22, HIGH); 
  analogWrite(ENA_m2, speedCarLB);

  digitalWrite(IN_23, LOW); 
  digitalWrite(IN_24, HIGH); 
  analogWrite(ENB_m2, speedCarLF);
}

void left(){
  digitalWrite(IN_11, LOW); 
  digitalWrite(IN_12, HIGH); 
  analogWrite(ENA_m1, speedCarRF);
    
  digitalWrite(IN_13, HIGH);
  digitalWrite(IN_14, LOW); 
  analogWrite(ENB_m1, speedCarRB);

  digitalWrite(IN_21, HIGH);
  digitalWrite(IN_22, LOW); 
  analogWrite(ENA_m2, speedCarLB);

  digitalWrite(IN_23, LOW); 
  digitalWrite(IN_24, HIGH); 
  analogWrite(ENB_m2, speedCarLF);
}

void right(){
  digitalWrite(IN_11, HIGH); 
  digitalWrite(IN_12, LOW); 
  analogWrite(ENA_m1, speedCarRF);
    
  digitalWrite(IN_13, LOW); 
  digitalWrite(IN_14, HIGH); 
  analogWrite(ENB_m1, speedCarRB);

  digitalWrite(IN_21, LOW); 
  digitalWrite(IN_22, HIGH); 
  analogWrite(ENA_m2, speedCarLB);

  digitalWrite(IN_23, HIGH); 
  digitalWrite(IN_24, LOW); 
  analogWrite(ENB_m2, speedCarLF);
}

void brake(){
  digitalWrite(IN_11, LOW); 
  digitalWrite(IN_12, LOW); 
  analogWrite(ENA_m1, speedCarRF);
    
  digitalWrite(IN_13, LOW); 
  digitalWrite(IN_14, LOW); 
  analogWrite(ENB_m1, speedCarRB);

  digitalWrite(IN_21, LOW); 
  digitalWrite(IN_22, LOW); 
  analogWrite(ENA_m2, speedCarLB);

  digitalWrite(IN_23, LOW); 
  digitalWrite(IN_24, LOW); 
  analogWrite(ENB_m2, speedCarLF);
}

void sensors(){
  byte lux=0;
  byte powernew=0;
  unsigned int x=0;
  float AcsValue=0.0,Samples=0.0,AvgAcs=0.0,AcsValueF=0.0;

  AcsValue = analogRead(A7);     //Read current sensor values   
  AcsValueF = (2.5 - (AcsValue * (5.0 / 1024.0)) )/0.185;

  TMP_Therm_ADunits = analogRead(analogPinForTMP); //NEED
  RV_Wind_ADunits = analogRead(analogPinForRV); //NEED
  RV_Wind_Volts = (RV_Wind_ADunits *  0.0048828125);//NEED 
  zeroWind_ADunits = -0.0006*((float)TMP_Therm_ADunits * (float)TMP_Therm_ADunits) + 1.0727 * (float)TMP_Therm_ADunits + 47.172;  //  13.0C  553  482.39 //NEED
  zeroWind_volts = (zeroWind_ADunits * 0.0048828125) - zeroWindAdjustment;  //NEED

  WindSpeed_MPH =  pow(((RV_Wind_Volts - zeroWind_volts) /.2300) , 2.7265);   

  LDRRawValue = analogRead(A6);             // read the value from the sensor
  LDRValue = round(LDRRawValue/(1023/255));     //Round off LDR value from (0-1023) to (0-255)
  LDRPercentage = (LDRRawValue/1024.0) * 100;
  resistorVoltage = ( (LDRRawValue / 1023) * 5 );

  vout = LDRRawValue/204.6;
  R = (11000-vout*220)/vout; // calculate the resistance
  lux= ((pow( R, (1/-0.8616)))/(pow( 10, (5.118/-0.8616))))*50; //lux calculation

  power = 11.1*abs(AcsValueF);
  powernew = powerold + power;
  powerold = power;

  /*Serial.print((float)WindSpeed_MPH);
  Serial.print(" mph");
  Serial.print("|");
  Serial.print(lux);
  Serial.print(" Lux");
  Serial.print("|");
  Serial.print(powernew); 
  Serial.print(" W"); 
  Serial.print("|");
  Serial.println("image");*/
}

void gyro() {

  while (test<=-1){
    digitalWrite(IN_11, HIGH); 
    digitalWrite(IN_12, LOW); 
    analogWrite(ENA_m1, speedCarRF);
    digitalWrite(IN_13, HIGH); 
    digitalWrite(IN_14, LOW); 
    analogWrite(ENB_m1, speedCarRB);
    delay(1);
  }
  while (test>=1){
    digitalWrite(IN_11, LOW); 
    digitalWrite(IN_12, HIGH);
    analogWrite(ENA_m1, speedCarRF);
    digitalWrite(IN_13, LOW); 
    digitalWrite(IN_14, HIGH); 
    analogWrite(ENB_m1, speedCarRB);
    delay(1);
  }
 delay(500);
}

void loop()
{
  if (!dmpReady) return;

  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) { // Get the Latest packet 
      #ifdef OUTPUT_READABLE_YAWPITCHROLL

          mpu.dmpGetQuaternion(&q, fifoBuffer);
          mpu.dmpGetGravity(&gravity, &q);
          mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
          test = ypr[0] * 180/M_PI;
      #endif
  }          
  float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
  int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
  float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
  int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
  float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
  int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
  float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
  int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph

  while ((distanceF>18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){ //MOVEMENT IN BOX 1~2,12~13~14 START IN SCENARIO 1
    
    front();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if (((distanceF>18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR<14)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0))||((distanceF<18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0))||((distanceF>18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0))){
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();

  while ((distanceF>18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){ //MOVEMENT IN BOX 2~5 AND 3~6~9, START IN SCENARIO 1
   
    left();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if (((distanceF<18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB<18)&&(distanceB!=0))||((distanceF>18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0))){
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();

  while ((distanceF<18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB<18)&&(distanceB!=0)){ //MOVEMENT IN BOX 5~2~3, START IN SCENARIO 1
   
    right();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if ((distanceF>18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){
      brake();
      delay(1000);
      front();
      delay(520); //REMEMBER TO CALIBRATE THIS DELAY BEFORE ACTUAL RUN AS IT IS HARD CODED!!!
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();

  while ((distanceF>18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){ //MOVEMENT IN BOX 9~8, START IN SCENARIO 1
   
    back();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if (((distanceF>18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB<18)&&(distanceB!=0))||((distanceF>18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB<18)&&(distanceB!=0))){
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();

  while ((distanceF>18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR<14)&&(distanceR!=0)&&(distanceB<18)&&(distanceB!=0)){ //MOVEMENT IN BOX 8~11, START IN SCENARIO 1
  
    left();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if ((distanceF>18)&&(distanceF!=0)&&(distanceL<10)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB<18)&&(distanceB!=0)){
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();

  while ((distanceF>18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB<18)&&(distanceB!=0)){ //MOVEMENT IN BOX 11~12, START IN SCENARIO 1
   
    front();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if ((distanceF>18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();

  while ((distanceF<18)&&(distanceF!=0)&&(distanceL>10)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){ //MOVEMENT IN BOX 11~8, START IN SCENARIO 2
   
    left();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if ((distanceF<18)&&(distanceF!=0)&&(distanceL<10)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();

  while ((distanceF<18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){ //MOVEMENT IN BOX 8~9, START IN SCENARIO 2

    back();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if ((distanceF>18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();

  while ((distanceF>18)&&(distanceF!=0)&&(distanceL<12)&&(distanceL!=0)&&(distanceR<12)&&(distanceR!=0)&&(distanceB<18)&&(distanceB!=0)){ //MOVEMENT IN BOX 4~0, START IN SCENARIO 2
   
    front();

    float voltsF = analogRead(IRsensorF)*0.0048828125;  // value from sensor * (5/1024)
    int distanceF = 13*pow(voltsF, -1); // worked out from datasheet graph
    float voltsL = analogRead(IRsensorL)*0.0048828125;  // value from sensor * (5/1024)
    int distanceL = 13*pow(voltsL, -1); // worked out from datasheet graph
    float voltsR = analogRead(IRsensorR)*0.0048828125;  // value from sensor * (5/1024)
    int distanceR = 13*pow(voltsR, -1); // worked out from datasheet graph
    float voltsB = analogRead(IRsensorB)*0.0048828125;  // value from sensor * (5/1024)
    int distanceB = 13*pow(voltsB, -1); // worked out from datasheet graph
    
    if ((distanceF>18)&&(distanceF!=0)&&(distanceL>12)&&(distanceL!=0)&&(distanceR>12)&&(distanceR!=0)&&(distanceB>18)&&(distanceB!=0)){
      brake();
      delay(1000);
      gyro();
      break;}
  }
  
  sensors();
}
