#include <SD.h>
#include <Adafruit_LSM9DS1.h>
#include <Adafruit_BMP3XX.h>
#include <bmp3.h>
#include <bmp3_defs.h>
#include <Servo.h>
#include <Wire.h>

//create objects
Adafruit_LSM9DS1 mpu;
Adafruit_BMP3XX bmp;
Servo servo_X;
Servo servo_Y;

//define vairables for imu sensor fusion
float pitchAngle=0.0;
float rollAngle=0.0;
float alpha=0.98; //complimetary filter weight (0.98 is standard but range from 0.95-0.99)

//define varibles
int newState=0;

//define variables for PID controller
double kp=2.0;
double ki=0.1;
double kd=0.5;

double desiredPitch=0.0;
double desiredRoll=0.0;

double lastErrorPitch=0.0;
double integralPitch=0.0;

double lastErrorRoll=0.0;
double integralRoll=0.0;


void setup() {
  // put your setup code here, to run once:
  //sets baud rate
  Serial.begin(115200);
  //set led outputs
  pinMode(1,OUTPUT);
  pinMode(2,OUTPUT);
  pinMode(3,OUTPUT);

  //initalize I2C
  Wire.begin();
  
  //test mpu connection
  if (!mpu.begin()){
    Serial.println("mpu not found");
  while (1);
  }
  else{
  digitalWrite(1,HIGH);
}

  //test bmp connection
  if(!bmp.begin_I2C()){
    Serial.println("bmp not found");
  while(1);
  }
  else{
    digitalWrite(2,HIGH);
  }

  //set servo pins
  servo_X.attach(12);
  servo_Y.attach(13);

  //bmp calibration
  //bmp filter
  bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_15);
  bmp.setPressureOversampling(BMP3_OVERSAMPLING_16X);
  bmp.setOutputDataRate(BMP3_ODR_50_HZ);
  //mpu calibartion
  //set IMU rates
  mpu.setupAccel(mpu.LSM9DS1_ACCELRANGE_16G, mpu.LSM9DS1_ACCELDATARATE_119HZ);
  mpu.setupGyro(mpu.LSM9DS1_GYROSCALE_2000DPS);
  

}

void loop() {
  // put your main code here, to run repeatedly:
  //state machine
  switch(newState){
    case 0: launchpad(); break;
    case 1: launch(); break;
    case 2: apogee(); break;
    case 3: recovery(); break;
  }

}

//create state for launch pad
void launchpad(){
  
  //set up SD card and data logging
  static bool initializeSD=false;


  //calulate bmp alttitude?
  //read mpu data
  sensors_event_t accel, gyro, temp, mag;
  mpu.getEvent(&accel, &gyro, &temp, &mag);
  //units are rad/s
  float gx=gyro.gyro.x;
  float gy=gyro.gyro.y;
  float gz=gyro.gyro.z;
  //units are m/s^2
  float ax=accel.acceleration.x;
  float ay=accel.acceleration.y;
  float az=accel.acceleration.z;

  float accelMag=sqrt(ax*ax+ay*ay+az*az);
  float gyroMag=sqrt(gx*gx+gy*gy+gz*gz);

  //if statement to switch cases
  if(abs(accelMag)>12||abs(gyroMag)>2){
    newState=1;
    Serial.println("launch mode detected");
  }
}

//launch state
void launch(){
  //read mpu gyroscope and accelerometer
  sensors_event_t accel, gyro, temp, mag;
  mpu.getEvent(&accel, &gyro, &temp, &mag);
  //units are rad/s
  float gx=gyro.gyro.x;
  float gy=gyro.gyro.y;
  float gz=gyro.gyro.z;
  //units are m/s^2
  float ax=accel.acceleration.x;
  float ay=accel.acceleration.y;
  float az=accel.acceleration.z;

  //calculate accelerometer angle in x axis (pitch)
  float accAngleX=atan2(ay,az)*180/PI;
  //calculate accelerometer angle in y axis (roll)
  float accAngleY=atan2(ax,az)*180/PI;
  //calulate gyro rate x axis
  float gyroRateX= gx*180/PI;
  //calulate gyro rate in y axis
  float gyroRateY= gy*180/PI;

  //loop timer for sensor fusion
  static unsigned long lastTime=0;
  //start timer
  unsigned long currentTime=micros();
  if (lastTime==0){
    lastTime=currentTime;
    return;
  }
  //find dt in seconds
  float dt=(currentTime-lastTime)/1000000.0;
  //update last time
  lastTime=currentTime;

  //fuse data in x axis with complimentary filter
  pitchAngle=alpha*(pitchAngle+gyroRateX*dt)+(1-alpha)*accAngleX;
  //fuse data in y axis with complimentary filter
  rollAngle=alpha*(rollAngle+gyroRateY*dt)+(1-alpha)*accAngleY;

  //calulate PID for pitch
  double pid_pitch_out=calculatePID(desiredPitch, pitchAngle, lastErrorPitch, integralPitch, dt);
  //calculate PID for roll
  double pid_roll_out=calculatePID(desiredRoll, rollAngle, lastErrorRoll, integralRoll, dt);

  //map pid values to servos
  int servo_X_pos=constrain(pid_pitch_out,0,180);
  int servo_Y_pos=constrain(pid_roll_out,0,180);

  //adjust servo position
  servo_X.write(servo_X_pos);
  servo_Y.write(servo_Y_pos);

  //data logging


  //safety
  if (abs(pitchAngle)>=40||abs(rollAngle)>=40){
    servo_X.write(90);
    servo_Y.write(90);
  }

  //if statement to switch cases


}

//PID calulation function
double calculatePID(double setPoint, double currentValue, double &lastError, double &integral, float dt){
  //calculate error
  double error=setPoint-currentValue;
  //integral (error over time)
  integral += error*dt;
  //derivative term (ROC of error)
  double derivative=(error-lastError)/dt;
  //pid calc
  double output=kp*error+ki*integral+kd*derivative;

  //save current error
  lastError=error;
  return output;
}


void apogee(){}


void recovery(){}
