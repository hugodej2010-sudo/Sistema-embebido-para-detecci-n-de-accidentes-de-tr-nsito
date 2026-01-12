#include<Wire.h>
float RateRoll, RatePitch, RateYaw;
float RateCalibrationRoll,RateCalibrationPitch,RateCalibrationYaw;
int RateCalibrationNumber;
float AccX,AccY,AccZ;
float AccZInertial;
float VelocityVertical;
float AngleRoll,AnglePitch;
uint32_t LoopTimer;
float KalmanAngleRoll=0,
        KalmanUncertaintyAngleRoll=2*2;
float KalmanAnglePitch=0,
        KalmanUncertaintyAnglePitch=2*2;

float Kalman1DOutput[]={0,0};

void kalman_1d(float KalmanState,
  float KalmanUncertainty,float KalmanInput,
  float KalmanMeasurement){
    KalmanState=KalmanState+0.004*KalmanInput;
    KalmanUncertainty=KalmanUncertainty+0.004
    *0.004*4*4;
    float KalmanGain=KalmanUncertainty*1/
    (1*KalmanUncertainty+3*3);
    KalmanState=KalmanState+KalmanGain*(
      KalmanMeasurement-KalmanState);
      KalmanUncertainty=(1-KalmanGain)*
      KalmanUncertainty;
      Kalman1DOutput[0]=KalmanState;
      Kalman1DOutput[1]=KalmanUncertainty;
      
  }
void gyro_signals(void){
  //Configuración de la resolución del giroscopio
  Wire.beginTransmission(0x68);
  Wire.write(0x1A);
  Wire.write(0x05);
  Wire.endTransmission();

  //Configuraciòn de la resolución del acelerómetro
  Wire.beginTransmission(0x68);
  Wire.write(0x1C);
  Wire.write(0x10);//+-8g
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);

  int16_t AccXLSB=Wire.read()<<8|Wire.read();
  int16_t AccYLSB=Wire.read()<<8|Wire.read();
  int16_t AccZLSB=Wire.read()<<8|Wire.read();


  Wire.beginTransmission(0x68);
  Wire.write(0x1B);
  Wire.write(0x8);
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x43);
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);

  int16_t GyroX=Wire.read()<<8|Wire.read();
  int16_t GyroY=Wire.read()<<8|Wire.read();
  int16_t GyroZ=Wire.read()<<8|Wire.read();

  RateRoll=(float)GyroX/65.5;
  RatePitch=(float)GyroY/65.5;
  RateYaw=(float)GyroZ/65.5;

  AccX=(float)AccXLSB/4096-0.03;//Si deseo camiar la resolucion de 8 a 16g debo modificar el4096 por 2048
  AccY=(float)AccYLSB/4096+0.01;
  AccZ=(float)AccZLSB/4096+0.04;

  AngleRoll=atan(AccY/sqrt(AccX*AccX+AccZ*AccZ))*1/(3.142/180);
  AnglePitch=atan(AccX/sqrt(AccY*AccY+AccZ*AccZ))*1/(3.142/180);

}
void setup() {
  Serial.begin(57600);
  pinMode(13,OUTPUT);
  digitalWrite(13,HIGH);
  Wire.setClock(400000);
  Wire.begin();
  delay(250);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
  for(RateCalibrationNumber=0;
  RateCalibrationNumber<2000;
  RateCalibrationNumber++){
    gyro_signals();
    RateCalibrationRoll+=RateRoll;
    RateCalibrationPitch+=RatePitch;
    RateCalibrationYaw+=RateYaw;
    delay(1);
  }
  RateCalibrationRoll/=2000;
  RateCalibrationPitch/=2000;
  RateCalibrationYaw/=2000;
  delay(1);
}

void loop() {
  gyro_signals();
  
  RateRoll-=RateCalibrationRoll;
  RatePitch-=RateCalibrationPitch;
  RateYaw-=RateCalibrationYaw;
  /*Serial.print("Roll rate [º/s]=");
  Serial.print(RateRoll);
  Serial.print("Pitch rate [º/s]=");
  Serial.print(RatePitch);
  Serial.print("Yaw rate [º/s]=");
  Serial.print(RateYaw);
  Serial.print("Acceleration X [g]=");
  Serial.print(AccX);
  Serial.print("Acceleration Y [g]=");
  Serial.print(AccY);
  Serial.print("Acceleration Z [g]=");
  Serial.print(AccZ);
  Serial.print("Roll angle [º]=");
  Serial.print(AngleRoll);
  Serial.print("Pitch angle [º]=");
  Serial.print(AnglePitch);
  Serial.println();*/
 
  kalman_1d(KalmanAngleRoll,
  KalmanUncertaintyAngleRoll,RateRoll,AngleRoll);
  KalmanAngleRoll=Kalman1DOutput[0];
  KalmanUncertaintyAngleRoll=Kalman1DOutput[1];
  kalman_1d(KalmanAnglePitch,
  KalmanUncertaintyAnglePitch,RatePitch,AnglePitch);
  KalmanAnglePitch=Kalman1DOutput[0];
  KalmanUncertaintyAnglePitch=Kalman1DOutput[1];

  //Serial.print("Roll angle [º]");
  Serial.print(KalmanAngleRoll);
  Serial.print(",");
  Serial.print(KalmanAnglePitch);
  Serial.print(",");
  Serial.print(AccX);
  Serial.print(",");
  Serial.print(AccY);
  Serial.print(",");
  Serial.print(AccZ);
  Serial.println();

  while(micros()-LoopTimer<4000);
  LoopTimer=micros();
}
