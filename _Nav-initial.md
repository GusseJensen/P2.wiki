//Heres the code for the initial navigation (12 - 04 - 18)

/*
 * Array sketch for navigation
 */
//ultrasound to be deleted
const int trigPin = 24;
const int echoPin = 22;
// defines variables
long duration;
int distance;
 
//distance
long stepdistanceL, stepdistanceR;
float distanceLeft, distanceRight = 0.00; 
//pins defined. 
const int PWMA = 6;
const int AIN2 = 8;
const int AIN1 = 9;
const int STBY = 7; 
const int BIN2 = 13; 
const int BIN1 = 12;
const int PWMB = 10;
const int encoderRA = 3;
const int encoderRB = 5;
const int encoderLA = 2;
const int encoderLB = 4;

//wheels
long Ltics, Rtics;
long Lerror, Rerror = 0; //for KP
long LlastE, RlastE = 0; 
long LerrorD, RerrorD = 0; //For KD
long LerrorI, RerrorI = 0;
int LPID;
int RPID;
float Lkp, Rkp = 1.0;
float Lkd, Rkd = 0.000;
float Lki, Rki = 0.0;
//desired speed
int DS = 200;
long Lspeed, Rspeed;
long leftTic, rightTic;
float oldleft, oldright;
long Time, oldTime;
//arrays.
int y = 0;
int x = 0;
int goalArray[] = {100, 2, 3, 4}; //note it counts, 0, 1, 2, 3. Meaning it only counts 3 variables
int avoidance[] = {0, 1, 2};

void setup() {
  // put your setup code here, to run once:
Serial.begin(9600);
pinMode(AIN1, OUTPUT);
pinMode(AIN2, OUTPUT);
pinMode(PWMA, OUTPUT);
pinMode(BIN1, OUTPUT);
pinMode(BIN2, OUTPUT); 
pinMode(PWMB, OUTPUT); 
pinMode(STBY, OUTPUT);
pinMode(encoderRA, INPUT);
pinMode(encoderRB, INPUT);
pinMode(encoderLA, INPUT);
pinMode(encoderLB, INPUT);

pinMode(trigPin, OUTPUT); // Sets the trigPin as an Output
pinMode(echoPin, INPUT); // Sets the echoPin as an Input

digitalWrite(STBY, HIGH);

attachInterrupt(digitalPinToInterrupt(encoderRA), stepR, RISING);
attachInterrupt(digitalPinToInterrupt(encoderLA), stepL, RISING);
}

void loop() {
  TICprsec();
  PID();
  distanceCalc();
  Serial.print("left: ");
  Serial.print(LPID);
  Serial.print(" rigth: ");
  Serial.println(RPID);
 /* Serial.print("  X t: ");
  Serial.print(x);
  Serial.print(" y T: ");
  Serial.print(y);
  Serial.print(" goalArray[x]  ");
  Serial.print(goalArray[x]); 
  Serial.print("  cm to finish: "); */
  int howfar = goalArray[0] - (distanceLeft + distanceRight)/2;
 /* Serial.print(howfar);
  Serial.print("  Distance: ");
  Serial.println(distance); */
  delay(500); //note LPID Does not work at all. I have found nothing in code or in wires.
  
if (y == 0){
switch(x){
  case 0:
    if ((distanceLeft < goalArray[0]) && (distanceRight < goalArray[0])) {
        (forward)();
 }
     else {
      x = 1;
     }
     break;
     case 1:
     still();
     break;

  default:  
  forward();
}
}

/*if (y != 0){
 switch(y)
  case 1:
  if (IRright && IRLeft == HIGH) {
  left();
  y = 2;
} else if (IRright == LOW && IRLeft == HIGH) {
  left();
  y = 2;
} else if (IRright == HIGH && IRLeft == LOW) {
  right();
  y = 3;
  }
  break;
  case 2: 
  drive forward for 3 seconds. 
  turn right.
  drive forwards for 3 seconds
  turn right.
  drive forwards for 3 seconds
  turn left
  y = 0;
  break;
  case 3: 
  drive forward for 3 seconds. 
  turn left.
  drive forwards for 3 seconds
  turn left.
  drive forwards for 3 seconds
  turn right
  y = 0;
  break;
}*/
}


void forward() {
  analogWrite(PWMA, 200);
 digitalWrite(AIN2, HIGH);
  analogWrite(PWMB, 200);
  digitalWrite(BIN2, HIGH); 
}

void still() {
 analogWrite(PWMA, 0);
 digitalWrite(AIN2, 0);
 analogWrite(PWMB, 0);
 digitalWrite(BIN2, 0); 
}

void left(){
  for(int l; l<100; l++) {
  analogWrite(PWMA, 200);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMB, 200);
  digitalWrite(BIN2, HIGH);
  Serial.println(l);
  if (l == 99) {
    analogWrite(PWMA, 0);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMB, 0);
  digitalWrite(BIN2, HIGH);
  Serial.println(l);
    delay(5000);
  }
}
}

void right(){
    for(int r; r<100; r++) {
  analogWrite(PWMA, 200);
  digitalWrite(AIN1, HIGH);
  analogWrite(PWMB, 200);
  digitalWrite(BIN1, HIGH);
  Serial.println(r);
  if (r == 99) {
    analogWrite(PWMA, 0);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMB, 0);
  digitalWrite(BIN2, HIGH);
  Serial.println(r);
    delay(5000);
  }
}
}

void stepR(){
   if (digitalRead(encoderRA)) {
    stepdistanceR++;
  }
  else {
    stepdistanceR--;
  }
  
   
}
void stepL() {
  if (digitalRead(encoderLA)){
  stepdistanceL++;
  }
  else {
    stepdistanceL--;
  }
}

void PID() {
  Lerror = DS - Lspeed;
  LerrorD = Lerror - LlastE;
  LPID = (Lerror*Lkp) + (LerrorI*Lki) + (LerrorD*Lkd);
  LerrorI = Lerror + LerrorI;
  LlastE = Lerror;
  
  Rerror = DS - Rspeed;
  RerrorD = Rerror - RlastE;
  RPID = (Rerror*Rkp) + (RerrorI*Rki) + (RerrorD*Rkd);
  RerrorI = Rerror + RerrorI;
  RlastE = Rerror;

  if (RerrorI < -1000| LerrorI < -1000){
  RerrorI = 0;
  LerrorI = 0;
  }
}

void distanceCalc() {
 distanceLeft = stepdistanceL * 0.0122;
 distanceRight = stepdistanceR * 0.0089;
}

void ultrasound() { //to be deleted.
  // Clears the trigPin
digitalWrite(trigPin, LOW);
delayMicroseconds(2);
// Sets the trigPin on HIGH state for 10 micro seconds
digitalWrite(trigPin, HIGH);
delayMicroseconds(10);
digitalWrite(trigPin, LOW);
// Reads the echoPin, returns the sound wave travel time in microseconds
duration = pulseIn(echoPin, HIGH);
// Calculating the distance
distance= duration*0.034/2;
}


void TICprsec() {
  leftTic = stepdistanceL;
  rightTic = stepdistanceR;
  Time = millis();
  Lspeed = (leftTic - oldleft)*1000 /((Time - oldTime));
  Rspeed = (rightTic - oldright)*1000 /((Time - oldTime));
  oldleft = leftTic;
  oldright = rightTic;
  oldTime = Time;
  delay(5);
}
