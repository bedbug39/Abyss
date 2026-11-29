#include <Arduino.h>

#include <WiFi.h>

#include <WebServer.h>

#include <esp_arduino_version.h>

#include <math.h>

#include "driver/gpio.h"



// ABYSS V2 - TANK DRIVE DISTANCE CONTROL

// ESP32-S3

// Two motor drivers: LEFT SIDE and RIGHT SIDE



// WiFi

const char* AP_NAME = "Rover-Distance";

const char* AP_PASSWORD = "ChangeMe12345";



// Motor driver pins

const int L_RPWM = 4;

const int L_LPWM = 5;

const int R_RPWM = 17;

const int R_LPWM = 18;

const int PIN_EN = 6;



// Motor direction

const int LEFT_POLARITY = +1;

const int RIGHT_POLARITY = -1;



// PWM

const int PWM_FREQ = 20000;

const int PWM_BITS = 10;

const int MAX_DUTY = 1023;



const int CH_LR = 0;

const int CH_LL = 1;

const int CH_RR = 2;

const int CH_RL = 3;



// Wheel calibration

const float WHEEL_DIAMETER = 0.054f;

const float WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAMETER;



// Encoder order: RF, LF, RR, LR

const float COUNTS_PER_TURN[4] = {

  1430.0f,

  1363.0f,

  1430.0f,

  1363.0f

};



// Encoder structure

struct Encoder {

  uint8_t pinA;

  uint8_t pinB;

  volatile int64_t count;

  volatile uint8_t prev;

};



Encoder enc[4] = {

  {14, 13, 0, 0}, // RF

  {12, 11, 0, 0}, // LF

  {9, 10, 0, 0},  // RR

  {7, 8, 0, 0}   // LR

};



portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;



const int8_t QDEC[16] = {

   0, -1, +1,  0,

  +1,  0,  0, -1,

  -1,  0,  0, +1,

   0, +1, -1,  0

};



// Encoder interrupt

void IRAM_ATTR encoderEdge(void* arg) {



  Encoder* e = (Encoder*)arg;



  portENTER_CRITICAL_ISR(&encMux);



  uint8_t curr =

    (gpio_get_level((gpio_num_t)e->pinA) << 1) |

    gpio_get_level((gpio_num_t)e->pinB);



  e->count += QDEC[(e->prev << 2) | curr];

  e->prev = curr;



  portEXIT_CRITICAL_ISR(&encMux);

}



// Get encoder counts

void getCounts(int64_t counts[4]) {



  portENTER_CRITICAL(&encMux);



  for(int i=0;i<4;i++){

    counts[i] = enc[i].count;

  }



  portEXIT_CRITICAL(&encMux);

}



// PWM setup

bool setupPWM(int pin, int channel) {



#if ESP_ARDUINO_VERSION_MAJOR >= 3

  if(!ledcAttach(pin,PWM_FREQ,PWM_BITS)){

    return false;

  }

  ledcWrite(pin,0);

#else

  if(ledcSetup(channel,PWM_FREQ,PWM_BITS)==0){

    return false;

  }

  ledcAttachPin(pin,channel);

  ledcWrite(channel,0);

#endif



  return true;

}



// PWM write

void writePWM(int pin, int channel, int duty) {



  duty = constrain(duty,0,MAX_DUTY);



#if ESP_ARDUINO_VERSION_MAJOR >= 3

  ledcWrite(pin,duty);

#else

  ledcWrite(channel,duty);

#endif

}



// Tank-drive motor control

void setMotor(int duty, bool left) {



  int rpwm = left ? L_RPWM : R_RPWM;

  int lpwm = left ? L_LPWM : R_LPWM;



  int rch = left ? CH_LR : CH_RR;

  int lch = left ? CH_LL : CH_RL;



  int polarity = left ? LEFT_POLARITY : RIGHT_POLARITY;



  duty = constrain(duty * polarity,-MAX_DUTY,MAX_DUTY);



  if(duty>=0){

    writePWM(lpwm,lch,0);

    writePWM(rpwm,rch,duty);

  }

  else{

    writePWM(rpwm,rch,0);

    writePWM(lpwm,lch,-duty);

  }

}



// Stop motors

void stopMotors() {



  setMotor(0,true);

  setMotor(0,false);

}



// Motion states

enum MotionState {

  IDLE,

  GOING,

  RETURNING,

  FAULT

};



// Explicit function declaration

void startMotion(MotionState mode, float distance);



MotionState state = IDLE;



WebServer server(80);



String statusMessage = "READY";



// Motor control values

const int CRUISE_DUTY = 480;

const int APPROACH_DUTY = 390;

const int MIN_DUTY = 350;

const int MAX_MOVING_DUTY = 580;

const int MAX_CORRECTION = 55;

const int PWM_STEP = 18;



// Safety

const unsigned long CONTROL_INTERVAL = 30;

const unsigned long STALL_TIMEOUT = 3000;

const unsigned long HEARTBEAT_TIMEOUT = 1200;

const unsigned long MAX_RUN_TIME = 60000;



const float ARRIVAL_TOLERANCE = 0.025f;



unsigned long lastControl = 0;

unsigned long lastHeartbeat = 0;

unsigned long motionStart = 0;



unsigned long lastWheelMove[4] = {0,0,0,0};



int64_t startCounts[4] = {0,0,0,0};

int64_t lastCounts[4] = {0,0,0,0};



float targetDistance = 0;

float currentDistance = 0;

float leftDistance = 0;

float rightDistance = 0;

float outboundDistance = 0;



int leftPWM = 0;

int rightPWM = 0;



bool canReturn = false;



// Stop motion

void stopMotion(String message, bool fault) {



  stopMotors();

  digitalWrite(PIN_EN,LOW);



  leftPWM = 0;

  rightPWM = 0;



  state = fault ? FAULT : IDLE;

  canReturn = false;



  statusMessage = message;

}



// Start motion

void startMotion(MotionState mode, float distance) {



  getCounts(startCounts);



  unsigned long now = millis();



  for(int i=0;i<4;i++){

    lastCounts[i] = startCounts[i];

    lastWheelMove[i] = now;

  }



  targetDistance = distance;

  currentDistance = 0;

  leftDistance = 0;

  rightDistance = 0;



  leftPWM = 0;

  rightPWM = 0;



  lastControl = now;

  lastHeartbeat = now;

  motionStart = now;



  state = mode;



  digitalWrite(PIN_EN,HIGH);



  statusMessage = mode == GOING ?

    "MOVING FORWARD" : "RETURNING HOME";

}



// Dashboard

const char PAGE[] PROGMEM = R"HTML(

<!DOCTYPE html>

<html>

<head>

<meta name="viewport" content="width=device-width,initial-scale=1">

<title>ABYSS V2</title>

<style>

body{

  background:#101820;

  color:white;

  font-family:Arial;

  padding:20px;

  max-width:500px;

  margin:auto;

}

.panel{

  background:#1c2935;

  padding:20px;

  border-radius:12px;

}

input{

  padding:12px;

  font-size:18px;

  width:90%;

}

button{

  padding:14px;

  margin-top:12px;

  font-size:16px;

  border:0;

  border-radius:6px;

}

.go{background:#50d7a2}

.home{background:#6bc4ff}

.stop{background:#ff6574}

#status{

  white-space:pre-line;

  line-height:1.8;

}

</style>

</head>

<body>

<div class="panel">

<h2>ABYSS V2 TANK DRIVE</h2>

<p>Encoder Distance Control</p>

<p>Distance (metres)</p>

<input id="distance" type="number"

min="0.2" max="5" step="0.1" value="0.5">

<br>

<button class="go" onclick="go()">GO</button>

<button class="home" onclick="home()">RETURN HOME</button>

<button class="stop" onclick="stop()">STOP</button>

<p id="status">Connecting...</p>

</div>

<script>

async function command(path){

  try{

    const r = await fetch(path,{cache:'no-store'});

    if(!r.ok) alert(await r.text());

  }

  catch(e){

    document.getElementById('status').textContent='Connection lost';

  }

}

function go(){

  let d = document.getElementById('distance').value;

  command('/go?d='+encodeURIComponent(d));

}

function home(){

  command('/home');

}

function stop(){

  command('/stop');

}

async function update(){

  try{

    let r = await fetch('/status',{cache:'no-store'});

    if(!r.ok) throw Error('offline');

    let s = await r.json();



    document.getElementById('status').textContent =

      'Mode: '+s.mode+

      '\nDistance: '+s.distance.toFixed(3)+' m'+

      '\nTarget: '+s.target.toFixed(3)+' m'+

      '\nLeft: '+s.left.toFixed(3)+' m'+

      '\nRight: '+s.right.toFixed(3)+' m'+

      '\nLeft PWM: '+s.leftPWM+

      '\nRight PWM: '+s.rightPWM+

      '\nReturn available: '+s.canReturn+

      '\n'+s.message;

  }

  catch(e){

    document.getElementById('status').textContent='Connection lost';

  }

}

setInterval(update,250);

update();

document.addEventListener('visibilitychange',()=>{

  if(document.hidden) navigator.sendBeacon('/stop');

});

window.addEventListener('pagehide',()=>{

  navigator.sendBeacon('/stop');

});

</script>

</body>

</html>

)HTML";



// Setup web routes

void setupRoutes(){



  server.on("/",HTTP_GET,[](){

    server.send_P(200,"text/html",PAGE);

  });



  server.on("/status",HTTP_GET,[](){



    lastHeartbeat = millis();



    String json = "{\"mode\":\"";



    if(state==GOING) json += "GOING";

    else if(state==RETURNING) json += "RETURNING";

    else if(state==FAULT) json += "FAULT";

    else json += "IDLE";



    json += "\",\"distance\":"+String(currentDistance,3);

    json += ",\"target\":"+String(targetDistance,3);

    json += ",\"left\":"+String(leftDistance,3);

    json += ",\"right\":"+String(rightDistance,3);

    json += ",\"leftPWM\":"+String(leftPWM);

    json += ",\"rightPWM\":"+String(rightPWM);

    json += ",\"canReturn\":"+String(canReturn?"true":"false");

    json += ",\"message\":\""+statusMessage+"\"}";



    server.send(200,"application/json",json);

  });



  server.on("/go",HTTP_GET,[](){



    if(state==GOING || state==RETURNING){

      server.send(409,"text/plain","Robot already moving");

      return;

    }



    if(!server.hasArg("d")){

      server.send(400,"text/plain","Missing distance");

      return;

    }



    String input = server.arg("d");

    bool valid = input.length()>0;

    int dots = 0;



    for(size_t i=0;i<input.length();i++){

      if(input[i]=='.') dots++;

      else if(input[i]<'0' || input[i]>'9') valid=false;

    }



    if(dots>1) valid=false;



    float distance = input.toFloat();



    if(!valid || !isfinite(distance) ||

       distance<0.2f || distance>5.0f){

      server.send(400,"text/plain","Distance must be 0.2 to 5 m");

      return;

    }



    canReturn = false;

    outboundDistance = 0;



    startMotion(GOING,distance);

    server.send(200,"text/plain","GO accepted");

  });



  server.on("/home",HTTP_GET,[](){



    if(state!=IDLE || !canReturn ||

       outboundDistance<0.1f){

      server.send(409,"text/plain","Return not available");

      return;

    }



    canReturn = false;

    startMotion(RETURNING,outboundDistance);



    server.send(200,"text/plain","RETURN accepted");

  });



  server.on("/stop",HTTP_ANY,[](){

    stopMotion("STOPPED BY USER",false);

    server.send(200,"text/plain","Stopped");

  });

}



// Main distance controller

void controlMotion(){



  if(state!=GOING && state!=RETURNING){

    return;

  }



  unsigned long now = millis();



  if(now-lastControl<CONTROL_INTERVAL){

    return;

  }



  lastControl = now;



  // Communication safety

  if(now-lastHeartbeat>HEARTBEAT_TIMEOUT){

    stopMotion("FAULT: Connection lost",true);

    return;

  }



  // Maximum movement time

  if(now-motionStart>MAX_RUN_TIME){

    stopMotion("FAULT: Time limit exceeded",true);

    return;

  }



  int64_t counts[4];

  getCounts(counts);



  float wheelDistance[4];



  for(int i=0;i<4;i++){



    if(counts[i]!=lastCounts[i]){

      lastWheelMove[i] = now;

      lastCounts[i] = counts[i];

    }



    // Encoder stall detection

    if(now-lastWheelMove[i]>STALL_TIMEOUT){

      stopMotion("FAULT: Encoder stopped",true);

      return;

    }



    wheelDistance[i] =

      (float)llabs(counts[i]-startCounts[i]) *

      WHEEL_CIRCUMFERENCE / COUNTS_PER_TURN[i];

  }



  // Tank drive distance

  rightDistance = (wheelDistance[0]+wheelDistance[2])/2.0f;

  leftDistance = (wheelDistance[1]+wheelDistance[3])/2.0f;



  currentDistance = (leftDistance+rightDistance)/2.0f;



  // Target reached

  if(currentDistance>=targetDistance-ARRIVAL_TOLERANCE){



    stopMotors();

    digitalWrite(PIN_EN,LOW);



    leftPWM = 0;

    rightPWM = 0;



    if(state==GOING){

      outboundDistance = currentDistance;

      canReturn = true;

      statusMessage = "FORWARD COMPLETE";

    }

    else{

      canReturn = false;

      statusMessage = "RETURN COMPLETE";

    }



    state = IDLE;

    return;

  }



  float remaining = targetDistance-currentDistance;



  int baseDuty = remaining<0.35f ?

                 APPROACH_DUTY : CRUISE_DUTY;



  // Left/right distance correction

  int correction = constrain(

    (int)((leftDistance-rightDistance)*450.0f),

    -MAX_CORRECTION,MAX_CORRECTION

  );



  int wantedLeft = constrain(

    baseDuty-correction,

    MIN_DUTY,MAX_MOVING_DUTY

  );



  int wantedRight = constrain(

    baseDuty+correction,

    MIN_DUTY,MAX_MOVING_DUTY

  );



  // Smooth PWM ramp

  leftPWM += constrain(

    wantedLeft-leftPWM,

    -PWM_STEP,PWM_STEP

  );



  rightPWM += constrain(

    wantedRight-rightPWM,

    -PWM_STEP,PWM_STEP

  );



  int direction = state==GOING ? 1 : -1;



  // Drive both sides

  setMotor(direction*leftPWM,true);

  setMotor(direction*rightPWM,false);

}



// Setup

void setup(){



  Serial.begin(115200);



  pinMode(PIN_EN,OUTPUT);

  digitalWrite(PIN_EN,LOW);



  // Initialize PWM

  if(!setupPWM(L_RPWM,CH_LR) ||

     !setupPWM(L_LPWM,CH_LL) ||

     !setupPWM(R_RPWM,CH_RR) ||

     !setupPWM(R_LPWM,CH_RL)){



    Serial.println("PWM initialization failed");



    while(true){

      delay(1000);

    }

  }



  stopMotors();



  // Initialize encoders

  for(int i=0;i<4;i++){



    pinMode(enc[i].pinA,INPUT_PULLUP);

    pinMode(enc[i].pinB,INPUT_PULLUP);



    enc[i].prev =

      (gpio_get_level((gpio_num_t)enc[i].pinA)<<1) |

      gpio_get_level((gpio_num_t)enc[i].pinB);



    attachInterruptArg(

      enc[i].pinA,encoderEdge,&enc[i],CHANGE

    );



    attachInterruptArg(

      enc[i].pinB,encoderEdge,&enc[i],CHANGE

    );

  }



  // Start WiFi

  WiFi.mode(WIFI_AP);



  if(!WiFi.softAP(AP_NAME,AP_PASSWORD)){

    Serial.println("WiFi failed");

    while(true){

      delay(1000);

    }

  }



  setupRoutes();

  server.begin();



  Serial.print("Open dashboard: http://");

  Serial.println(WiFi.softAPIP());

}



// Main loop

void loop(){



  server.handleClient();

  controlMotion();



  // USB Serial emergency stop

  if(Serial.available()){

    char c = Serial.read();



    if(c=='x' || c=='X'){

      stopMotion("SERIAL STOP",false);

    }

  }

}
