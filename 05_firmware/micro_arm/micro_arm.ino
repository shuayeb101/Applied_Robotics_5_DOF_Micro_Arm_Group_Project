// CT6056 P2 - Arduino/PCA9685 firmware, AI-assisted draft.
// STOP holds last commanded PWM; it is not an emergency power disconnect.
// No servo feedback: reported angles are commanded estimates, not measurements.
// HOME uses a direct interpolated path; approve only after physical path review.
// Host must send PING or STATUS at least once per second during motion.
// No motion queue; commands received while busy are rejected.
// A sequence-number protocol and full physical collision model remain integration tasks.

// ============================================================================
// 01. LIBRARIES
// UPGRADE: Add parsing and numerical-validation headers.
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

// ============================================================================
// 02. HARDWARE CONFIGURATION AND CALIBRATION
// UPGRADE: Retain five named servos and PCA9685 channels; add per-joint calibration and commissioning locks.
// ============================================================================

Adafruit_PWMServoDriver pwm;
// Physical commissioning configuration. Do not set true until the tutor and
// team verify every calibration value, startup pose and independent power cut.
const bool HARDWARE_APPROVED = false;
const bool PATHS_APPROVED = false;
// requires real collision/path validation
const uint8_t N=5;
const uint8_t servoPins[N]= {
    0,1,2,3,4
};
// PCA9685 channels, not Arduino pins
const char* const servoNames[N] = {
    "Servo Base",
    "Servo Swing",
    "Servo Arm One",
    "Servo Arm Two",
    "Servo Gripper"
};
const int lo[N]= {
    0,10,0,0,30
}, hi[N]= {
    180,170,180,180,150
};
const int home[N]= {
    90,90,90,90,90
};
// provisional; verify physical pose
const int pulseMin[N]= {
    150,150,150,150,150
};
// provisional PCA9685 counts
const int pulseMax[N]= {
    600,600,600,600,600
};
const int direction[N]= {
    1,1,1,1,1
};
// servo pulse direction
const float ikOffset[2]= {
    0,0
};
// calibrated servo angle at mathematical zero
const int ikSign[2]= {
    1,1
};

// ============================================================================
// 03. MOTION AND CONTROLLER STATE
// NEW FEATURE: Track arming, targets, timing, faults and bounded serial input.
// ============================================================================

bool driverReady=false, armed=false;
float pos[N], startPos[N], target[N];
const float L1=100, L2=100;
// provisional millimetres
float speedDeg=10;
const unsigned long TIMEOUT=2000, UPDATE=20;
unsigned long lastContact=0, started=0, duration=0, lastUpdate=0;
enum Mode {
    IDLE,MOVING,STOPPED,FAULT
};
Mode mode=IDLE;
const char* lastError="NONE";
char line[96];
uint8_t used=0;
bool overflow=false;

// ============================================================================
// 04. SAFETY STATE AND FAULT HANDLING
// NEW FEATURE: Explicit IDLE, MOVING, STOPPED and FAULT states; hold the last commanded position on failure.
// ============================================================================

const char* stateName() {
    switch(mode) {
        case IDLE:return "IDLE";
        case MOVING:return "MOVING";
        case STOPPED:return "STOPPED";
        default:return "FAULT";
    }
}
void hold(Mode m) {
    for(uint8_t i=0;i<N;i++) target[i]=pos[i];
    mode=m;
}
void fail(const char* why) {
    hold(FAULT);
    lastError=why;
    Serial.print(F("ERR "));
    Serial.println(why);
}

// ============================================================================
// 05. PHYSICAL PWM OUTPUT
// FIX: Validate joint index and angle before array access; use per-joint pulse calibration and check the PWM return code.
// ============================================================================

bool writeJoint(uint8_t i,float angle) {
    if(!armed || !driverReady || i>=N || !isfinite(angle) || angle<lo[i] || angle>hi[i])return false;
    float fraction=angle/180.0f;
    if(direction[i]<0)fraction=1-fraction;
    uint16_t count=(uint16_t)round(pulseMin[i]+fraction*(pulseMax[i]-pulseMin[i]));
    return pwm.setPWM(servoPins[i],0,count)==0;
}

// ============================================================================
// 06. STATUS REPORTING
// NEW FEATURE: Report named joints, commanded positions, targets, speed, state and communication health.
// ============================================================================

void status() {
    Serial.print(F("STATUS commanded_only state="));
    Serial.print(stateName());
    Serial.print(F(" armed="));
    Serial.print(armed);
    Serial.print(F(" speed_deg_s="));
    Serial.print(speedDeg);
    Serial.print(F(" last_error="));
    Serial.print(lastError);
    Serial.print(F(" contact_age_ms="));
    Serial.print(millis()-lastContact);
    for(uint8_t i=0;i<N;i++) {
        Serial.print(F(" J"));
        Serial.print(i);
        Serial.print('(');
        Serial.print(servoNames[i]);
        Serial.print(F(")="));
        Serial.print(pos[i],2);
        Serial.print('/');
        Serial.print(target[i],2);
    }
    Serial.println();
}

// ============================================================================
// 07. INPUT AND PATH VALIDATION
// FIX: Reject malformed numeric values and out-of-range angles instead of silently clamping them.
// ============================================================================

bool number(const char* s,float &v) {
    if(!s || !*s)return false;
    char* end;
    errno=0;
    v=strtod(s,&end);
    return end!=s && *end=='\0' && errno!=ERANGE && isfinite(v);
}
bool jointOK(uint8_t i,float a) {
    return i<N && isfinite(a) && a>=lo[i] && a<=hi[i];
}
// Provisional planar workspace only; not a physical collision model.
bool workspace(float a,float b) {
    a=(a-ikOffset[0])/ikSign[0];
    b=(b-ikOffset[1])/ikSign[1];
    float r=PI/180.0f;
    float x=L1*cos(a*r)+L2*cos((a+b)*r);
    float y=L1*sin(a*r)+L2*sin((a+b)*r);
    return x>=-0.01f && y>=-0.01f && y<=200.01f;
}
// UPGRADE: Sample intermediate joint positions and planar workspace, not just the endpoint.
bool pathOK(const float* dest) {
    // Sample the simulated planar path. Physical geometry is not known.
    for(int k=0;k<=100;k++) {
        float t=k/100.0f;
        for(uint8_t i=0;i<N;i++)if(!jointOK(i,pos[i]+t*(dest[i]-pos[i])))return false;
        if(!workspace(pos[2]+t*(dest[2]-pos[2]),pos[3]+t*(dest[3]-pos[3])))return false;
    }
    return true;
}

// ============================================================================
// 08. NON-BLOCKING MOTION AND SPEED CONTROL
// UPGRADE: Replace blocking step-and-delay loops with synchronised cubic interpolation and timed updates.
// ============================================================================

void beginMove(const float* dest,const char* cmd) {
    if(mode!=IDLE) {
        Serial.println(F("ERR NOT_IDLE"));
        return;
    }
    if(!armed || !PATHS_APPROVED) {
        Serial.println(F("ERR COMMISSIONING_LOCK"));
        return;
    }
    if(!pathOK(dest)) {
        fail("JOINT_PATH_LIMIT");
        return;
    }
    float maxDelta=0;
    for(uint8_t i=0;i<N;i++) {
        startPos[i]=pos[i];
        target[i]=dest[i];
        float d=fabs(target[i]-pos[i]);
        if(d>maxDelta)maxDelta=d;
    }
    // Cubic easing has peak velocity 1.5 times average velocity.
    duration=(unsigned long)ceil(1500.0f*maxDelta/speedDeg);
    started=lastUpdate=lastContact=millis();
    mode=MOVING;
    Serial.print(F("ACK "));
    Serial.println(cmd);
    if(!duration) {
        hold(IDLE);
        Serial.println(F("DONE"));
        status();
    }
}
// NEW FEATURE: Check communication timeout on every motion update; report completion.
void tick() {
    if(mode!=MOVING)return;
    unsigned long now=millis();
    if(now-lastContact>=TIMEOUT) {
        fail("TIMEOUT");
        return;
    }
    if(now-lastUpdate<UPDATE && now-started<duration)return;
    lastUpdate=now;
    float t=(float)(now-started)/duration;
    if(t>1)t=1;
    float u=t*t*(3-2*t);
    for(uint8_t i=0;i<N;i++) {
        float next=startPos[i]+u*(target[i]-startPos[i]);
        if(fabs(next-pos[i])<0.001f && t<1)continue;
        if(!writeJoint(i,next)) {
            armed=false;
            fail("PWM_WRITE_FAILED_POWER_OFF");
            return;
        }
        pos[i]=next;
    }
    if(t>=1) {
        hold(IDLE);
        Serial.println(F("DONE"));
        status();
    }
}

// ============================================================================
// 09. INVERSE KINEMATICS
// UPGRADE: Evaluate both elbow branches, guard numerical boundaries and select a feasible provisional path.
// ============================================================================

void cartesian(float x,float y) {
    if(mode!=IDLE) {
        Serial.println(F("ERR NOT_IDLE"));
        return;
    }
    if(fabs(x)>200 || fabs(y)>200 || x<0 || y<0) {
        fail("WORKSPACE");
        return;
    }
    float c=(x*x+y*y-L1*L1-L2*L2)/(2*L1*L2);
    if(c < -1.000001f || c > 1.000001f) {
        fail("UNREACHABLE");
        return;
    }
    if(c<-1)c=-1;
    if(c>1)c=1;
    if(x*x+y*y<0.0001f) {
        fail("SINGULAR_TARGET");
        return;
    }
    float best=1e9f, aBest=0,bBest=0;
    bool found=false;
    for(int sign=-1;sign<=1;sign+=2) {
        float b=atan2(sign*sqrt(max(0.0f,1-c*c)),c);
        float a=atan2(y,x)-atan2(L2*sin(b),L1+L2*cos(b));
        a*=180.0f/PI;
        b*=180.0f/PI;
        a=ikOffset[0]+ikSign[0]*a;
        b=ikOffset[1]+ikSign[1]*b;
        if(!jointOK(2,a)||!jointOK(3,b))continue;
        bool safe=true;
        for(int k=0;k<=100;k++) {
            float t=k/100.0f;
            if(!workspace(pos[2]+t*(a-pos[2]),pos[3]+t*(b-pos[3]))) {
                safe=false;
                break;
            }
        }
        if(!safe)continue;
        float cost=fabs(a-pos[2])+fabs(b-pos[3]);
        if(cost<best) {
            best=cost;
            aBest=a;
            bBest=b;
            found=true;
        }
    }
    if(!found) {
        fail("NO_FEASIBLE_IK_PATH");
        return;
    }
    float dest[N];
    memcpy(dest,pos,sizeof(dest));
    dest[2]=aBest;
    dest[3]=bBest;
    beginMove(dest,"XY");
}

// ============================================================================
// 10. SERIAL COMMAND PROCESSING
// UPGRADE: Parse complete commands and support both original GUI syntax and worksheet syntax.
// ============================================================================

void command(char* s) {
    char* tok[5];
    uint8_t n=0;
    char* p=strtok(s," \t\r");
    while(p && n<5) {
        tok[n++]=p;
        p=strtok(NULL," \t\r");
    }
    if(!n)return;
    if(p || n==5) {
        fail("FORMAT");
        return;
    }
    // NEW FEATURE: STOP, STATUS and PING remain available during motion.
    if(!strcmp(tok[0],"STOP") && n==1) {
        if(mode!=FAULT)hold(STOPPED);
        Serial.println(F("ACK STOP"));
        status();
        return;
    }
    if(!strcmp(tok[0],"STATUS") && n==1) {
        lastContact=millis();
        status();
        return;
    }
    if(!strcmp(tok[0],"PING") && n==1) {
        lastContact=millis();
        Serial.println(F("ACK PING"));
        return;
    }
    // ARM is explicit operator confirmation of a verified physical HOME pose.
    // Keep servo V+ disconnected until commissioning checks are complete.
    if(!strcmp(tok[0],"ARM") && n==1) {
        // NEW FEATURE: Commissioning lock prevents unapproved physical movement.
        if(!HARDWARE_APPROVED || !PATHS_APPROVED || !driverReady || mode!=IDLE || armed) {
            Serial.println(F("ERR ARM_LOCKED"));
            return;
        }
        armed=true;
        for(uint8_t i=0;i<N;i++)if(!writeJoint(i,home[i])) {
            armed=false;
            fail("PWM_WRITE_FAILED_POWER_OFF");
            return;
        }
        lastContact=millis();
        Serial.println(F("ACK ARM"));
        status();
        return;
    }
    // NEW FEATURE: Explicit fault reset; do not replay the rejected target.
    if(!strcmp(tok[0],"RESET_FAULT") && n==1) {
        if(mode!=FAULT && mode!=STOPPED) {
            Serial.println(F("ERR RESET_NOT_REQUIRED"));
            return;
        }
        if(!armed && HARDWARE_APPROVED) {
            Serial.println(F("ERR POWER_CYCLE_AND_VERIFY_POSE"));
            return;
        }
        hold(IDLE);
        lastError="NONE";
        lastContact=millis();
        Serial.println(F("ACK RESET_FAULT"));
        status();
        return;
    }
    if(mode==FAULT || mode==STOPPED) {
        Serial.println(F("ERR RESET_REQUIRED"));
        return;
    }
    float a,b;
    // NEW FEATURE: Bounded speed in degrees per second; reject changes while busy.
    if(!strcmp(tok[0],"SPEED") && n==2) {
        if(!number(tok[1],a)||a<5||a>30) {
            fail("SPEED_RANGE");
            return;
        }
        if(mode!=IDLE) {
            Serial.println(F("ERR BUSY"));
            return;
        }
        speedDeg=a;
        lastContact=millis();
        Serial.print(F("ACK SPEED "));
        Serial.println(speedDeg);
        return;
    }
    // NEW FEATURE: HOME and XY requests pass through the motion safety gate.
    if(!strcmp(tok[0],"HOME") && n==1) {
        float dest[N];
        for(uint8_t i=0;i<N;i++)dest[i]=home[i];
        beginMove(dest,"HOME");
        return;
    }
    if(!strcmp(tok[0],"XY") && n==3) {
        if(!number(tok[1],a)||!number(tok[2],b)) {
            fail("XY_FORMAT");
            return;
        }
        cartesian(a,b);
        return;
    }
    // Support both worksheet S 2 90 and legacy GUI S2 90.
    // FIX: Validate the complete joint identifier and numeric angle before indexing.
    const char* j=NULL;
    const char* v=NULL;
    if(!strcmp(tok[0],"S") && n==3) {
        j=tok[1];
        v=tok[2];
    }
    else if(tok[0][0]=='S' && strlen(tok[0])==2 && n==2) {
        j=tok[0]+1;
        v=tok[1];
    }
    if(j) {
        if(strlen(j)!=1 || j[0]<'0'||j[0]>'4'||!number(v,a)) {
            fail("JOINT_FORMAT");
            return;
        }
        uint8_t i=j[0]-'0';
        if(!jointOK(i,a)) {
            fail("JOINT_LIMIT");
            return;
        }
        float dest[N];
        memcpy(dest,pos,sizeof(dest));
        dest[i]=a;
        beginMove(dest,"S");
        return;
    }
    fail("UNKNOWN_OR_MALFORMED_COMMAND");
}

// ============================================================================
// 11. SAFE STARTUP AND PCA9685 INITIALISATION
// FIX: Replace the invalid servoPins[0 - 4] access with bounded loops. Start disarmed, with outputs disabled.
// ============================================================================

void setup() {
    Serial.begin(115200);
    for(uint8_t i=0;i<N;i++)pos[i]=target[i]=home[i];
    // No position command on boot. PCA9685 outputs are disabled before arming.
    Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(3000,true);
#endif
    driverReady=pwm.begin();
    if(driverReady) {
        pwm.setOscillatorFrequency(27000000);
        pwm.setPWMFreq(50);
        for(uint8_t i=0;i<N;i++)if(pwm.setPWM(servoPins[i],0,4096)!=0)driverReady=false;
    }
    lastContact=millis();
    if(!driverReady)fail("PCA9685_INIT_FAILED");
    else Serial.println(F("READY DISARMED - VERIFY PHYSICAL POSE BEFORE ARM"));
    status();
}

// ============================================================================
// 12. MAIN LOOP AND SERIAL BUFFERING
// UPGRADE: Replace blocking readStringUntil with bounded incremental line processing.
// ============================================================================

void loop() {
    // Bounded serial processing keeps motion/watchdog responsive.
    for(uint8_t k=0;k<32 && Serial.available();k++) {
        char c=Serial.read();
        if(c=='\n') {
            if(overflow)fail("LINE_TOO_LONG_OR_INVALID");
            else {
                line[used]='\0';
                command(line);
            }
            used=0;
            overflow=false;
        }
        else if(!overflow) {
            if(used>=sizeof(line)-1 || (c<32 && c!='\r' && c!='\t') || c>126)overflow=true;
            else line[used++]=c;
        }
    }
    tick();
}

