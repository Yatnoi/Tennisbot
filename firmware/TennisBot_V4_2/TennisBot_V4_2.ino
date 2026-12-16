/* TennisBot ROB-27477 motor controller V4.2 (V4.1 with a higher voltage ceiling).
 * Same sketch for both wheels: set ADDRESS below, 0x10 = left, 0x11 = right.
 * V4.1 adds SET_ZERO (0x18): the host sends a stored direction and electrical
 * zero, measured once with CALIBRATE, and the motor becomes READY without the
 * alignment sweep. This lets the robot recover from a fault on the ground,
 * where the sweep is unreliable. CALIBRATE still works for re-measuring.
 * V4.2 raises the motor voltage ceiling from 3.0 V to 6.0 V, and the share of
 * the supply the host may ask for from 1/4 to 45%. Sine PWM can apply at most
 * half the supply, so 45% keeps a little headroom. 12 V supply: up to 5.4 V;
 * 4S pack (14.8 V or more): up to 6.0 V. ROB-27477: 12 V rated, 1.1 A rated
 * continuous, 117 RPM/V, about 7 ohm (estimated from the ratings), so 6 V
 * gives about 0.8 A at stall: under the rated current. Protocol unchanged.
 * Target: STM32F103, STM32duino 3.1.0, SimpleFOC 2.3.5.
 * No current feedback: the voltage ceiling is the only current limit. Use an
 * independent cutoff (fuse or supply current limit).
 * No automatic startup movement; calibration and ARM require explicit commands.
 * Protocol V4 retains V3 packet layouts but requires a V4 host.
 */
#include <Arduino.h>
#include <Wire.h>
#include <SimpleFOC.h>
#include <math.h>
#include <stdint.h>

constexpr uint8_t ADDRESS=0x10;  // 0x10 = LEFT wheel, 0x11 = RIGHT wheel
constexpr uint8_t VERSION=4;     // protocol unchanged except the added SET_ZERO
constexpr uint32_t SDA_PIN=PB9, SCL_PIN=PB8, ENC=PA15;
constexpr uint32_t U=PA10, V=PA9, W=PA8, EN=PB10;
constexpr uint32_t NRST=PA5, NSLP=PA6, NFLT=PA7;
constexpr int POLE_PAIRS=11;
constexpr float TAU=6.28318530718f, RPM_TO_RAD=TAU/60.0f;
constexpr uint16_t MAX_CAP_MV=6000, ALIGN_CAP_MV=1000;
constexpr uint32_t TIMEOUT_MS=200, ENC_TIMEOUT_US=20000;
constexpr uint32_t ENC_TIMER_TARGET_HZ=4000000;
constexpr uint32_t FOC_US=1000, MOTION_US=5000, PUB_MS=5;
constexpr float MAX_RPM=467.0f, OVERSPEED_RPM=550.0f;
// Configurable settings, stored in integer wire units. Index 0 unused.
// RPM limit, RPM/s, mV/s, filter ms, alignment mV, stall ms,
// stall cap fraction (per mille), stall movement centidegrees,
// hold/sweep/settle/final ms, electrical error mrad, return error mrad.
constexpr uint8_t PARAM_COUNT=14;
uint16_t settings[PARAM_COUNT+1]={0,200,80,3000,30,1000,500,500,300,700,1500,250,700,500,50};
constexpr uint16_t PARAM_MIN[PARAM_COUNT+1]={0,10,10,100,5,300,250,200,100,300,700,100,300,100,10};
constexpr uint16_t PARAM_MAX[PARAM_COUNT+1]={0,467,1000,20000,150,1500,1500,900,600,1500,3000,1000,1500,700,80};
constexpr float DEFAULT_P=0.08f, DEFAULT_I=0.5f; // untuned bench starting values
// Stall detection is a motion heuristic, not a thermal/current measurement.

// Keep TIM2 encoder hardware from V2. SimpleFOC owns only TIM1 motor PWM.
uint32_t encTimerHz=0, periodTicks=0, acceptedHighTicks=0, acceptedPeriodTicks=0, lastFrameUs=0;
bool haveFirstRise=false, havePeriod=false, seen=false, encoderValid=false;
float shaftAngle=0;
uint16_t angleCd=0;

// PWM input: TI1/CH1 rising edges capture period and reset counter;
// TI1/CH2 falling edges capture high time. Both edges are timestamped in
// hardware even if the CPU is busy with I2C or motor PWM. No timer IRQ needed.
void initEncoderCapture() {
  pinMode(ENC,INPUT);
  __HAL_RCC_AFIO_CLK_ENABLE();
  // Partial remap 1 puts TIM2_CH1 on PA15. Preserve I2C remap and SWD;
  // explicitly set SWJ bits because MAPR's SWJ field is write-only on F1.
  MODIFY_REG(AFIO->MAPR, AFIO_MAPR_TIM2_REMAP | AFIO_MAPR_SWJ_CFG,
             AFIO_MAPR_TIM2_REMAP_PARTIALREMAP1 | AFIO_MAPR_SWJ_CFG_JTAGDISABLE);
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM2_FORCE_RESET();
  __HAL_RCC_TIM2_RELEASE_RESET();
  uint32_t clock=HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) >= RCC_CFGR_PPRE1_DIV2) clock*=2U;
  uint32_t divider=(clock+ENC_TIMER_TARGET_HZ/2U)/ENC_TIMER_TARGET_HZ;
  if (!divider || divider>65536U) return; // fail closed: encoder stays invalid
  encTimerHz=clock/divider;
  if (encTimerHz<2000000U || encTimerHz>8000000U) { encTimerHz=0; return; }
  TIM2->CR1=TIM_CR1_URS; // only counter overflow sets UIF, not slave resets
  TIM2->PSC=divider-1U;
  TIM2->ARR=0xffffU;
  TIM2->CCMR1=TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_1; // direct TI1, indirect TI1
  TIM2->SMCR=TIM_SMCR_TS_2 | TIM_SMCR_TS_0 | TIM_SMCR_SMS_2; // TI1FP1, reset mode
  TIM2->EGR=TIM_EGR_UG; // load prescaler
  TIM2->SR=0;
  TIM2->CCER=TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC2P;
  TIM2->CR1|=TIM_CR1_CEN;
}
// Service captured values, rather than timing edges in software. The newest
// falling capture is paired with the most recent full period; adjacent periods
// are interchangeable for this fixed-frequency PWM encoder. Reading CCRx clears
// its CCxIF. No register is read unless its capture flag was observed.
void serviceEncoderCapture() {
  if (!encTimerHz) return;
  const uint32_t status=TIM2->SR;
  if (status & TIM_SR_UIF) {
    // Timer overflow means no timely rising edge. Re-prime after signal loss.
    // Drop pending captures because their cycle may span the overflow.
    TIM2->SR=0;
    haveFirstRise=false; havePeriod=false; seen=false;
    return;
  }
  if (status & TIM_SR_CC1IF) {
    const uint32_t p=TIM2->CCR1;
    if (haveFirstRise) {
      havePeriod=(p*1000000ULL >= 600ULL*encTimerHz &&
                  p*1000000ULL <= 1500ULL*encTimerHz);
      if (havePeriod) periodTicks=p; else seen=false;
    }
    haveFirstRise=true;
  }
  if (status & TIM_SR_CC2IF) {
    const uint32_t h=TIM2->CCR2;
    if (havePeriod) {
      if (h*1000000ULL >= 2ULL*encTimerHz && h<periodTicks) {
        acceptedHighTicks=h; acceptedPeriodTicks=periodTicks;
        lastFrameUs=micros(); seen=true;
      } else { seen=false; }
    }
  }
  // Overcapture only means an older edge was replaced; the most recent CCR
  // is still a hardware timestamp. Clear these sticky flags, not new CCxIFs.
  if (status & (TIM_SR_CC1OF | TIM_SR_CC2OF))
    TIM2->SR=~(uint32_t)(TIM_SR_CC1OF | TIM_SR_CC2OF);
}
void sampleEncoder() {
  serviceEncoderCapture();
  encoderValid=seen && acceptedPeriodTicks && acceptedHighTicks<acceptedPeriodTicks &&
               (uint32_t)(micros()-lastFrameUs)<ENC_TIMEOUT_US;
  if (encoderValid) {
    float code=constrain((float)acceptedHighTicks*4119.0f/(float)acceptedPeriodTicks-16.0f,0.0f,4095.0f);
    shaftAngle=code*TAU/4096.0f;
    angleCd=(uint16_t)(code*36000.0f/4096.0f);
  }
}

// GenericSensor returns a negative value on invalid input (v2.3.5 ignores it).
float readEncoderAngle() { sampleEncoder(); return encoderValid ? shaftAngle : -1.0f; }
GenericSensor sensor(readEncoderAngle);
BLDCMotor motor(POLE_PAIRS); // no R or KV: velocity PI output is VOLTS
// EN is deliberately NOT passed to SimpleFOC. Application owns physical gate.
BLDCDriver3PWM driver(U,V,W);

enum State : uint8_t { UNCONFIGURED=0, UNCALIBRATED=1, CALIBRATING=2,
                       READY=3, ARMED=4, RUNNING=5, FAULT=6 };
enum Fault : uint8_t { DRIVER=1, ENCODER=2, WATCHDOG=4, STALL=8,
                      OVERSPEED=16, ALIGNMENT=32, INIT=64, BAD_COMMAND=128 };
enum Command : uint8_t { STOP=0x03, CONFIG=0x04, CALIBRATE=0x05, KEEPALIVE=0x07,
                        SET_RPM=0x10, SET_VQ=0x11, SET_PI=0x12,
                        READ_CONFIG=0x13, ARM=0x14, CLEAR_FAULT=0x15,
                        READ_PARAM=0x16, SET_PARAM=0x17, SET_ZERO=0x18 };
State state=UNCONFIGURED;
uint8_t faults=0;
bool libraryOK=false, sensorReady=false, gateOn=false, calibrated=false, voltageMode=false;
uint16_t busMv=0, capMv=0;
float targetRPM=0, rampRPM=0, targetV=0, measuredRPM=0;
float kp=DEFAULT_P, ki=DEFAULT_I;
uint32_t lastCommand=0, lastFOC=0, lastMotion=0, lastPub=0;
uint32_t calStart=0, stallStart=0;
float calInitial=0, calForward=0, calReturn=0, stallPosition=0;
float estimatedPP=0;
uint8_t calStage=0;
bool stallTracking=false;
volatile uint8_t mailbox[5], pending=0;
volatile bool stopPending=false, configReadPending=false;
volatile uint8_t paramReadPending=0;
volatile uint16_t publishedSettings[PARAM_COUNT+1]={};
volatile uint8_t tx[16]={0xA5,VERSION,UNCONFIGURED};
volatile uint8_t cfgTx[16]={0xA6,VERSION};

uint16_t u16(const uint8_t* p) { return uint16_t(p[0]) | (uint16_t(p[1])<<8); }
void put16(uint8_t* p,uint16_t v) { p[0]=uint8_t(v); p[1]=uint8_t(v>>8); }
void put32(uint8_t* p,uint32_t v) { for (int i=0;i<4;i++) p[i]=uint8_t(v>>(8*i)); }
int16_t scaled16(float x,float scale) {
  if (!isfinite(x)) return 0;
  return int16_t(lroundf(constrain(x*scale,-32768.0f,32767.0f)));
}
float approach(float current,float target,float step) {
  return current+constrain(target-current,-step,step);
}
float rawSign() { return motor.sensor_direction==Direction::CCW ? -1.0f : 1.0f; }

void receiveCommand(int n) {
  uint8_t b[5]; int count=0;
  while (Wire.available()) { int x=Wire.read(); if(count<5) b[count]=uint8_t(x); ++count; }
  if(count!=n || count<1 || count>5) return;
  configReadPending=false; paramReadPending=0;
  if(b[0]==READ_PARAM && count==2 && b[1]>=1 && b[1]<=PARAM_COUNT) { paramReadPending=b[1]; return; }
  if(b[0]==READ_CONFIG && count==1) { configReadPending=true; return; }
  if(b[0]==STOP && count==1) { stopPending=true; pending=0; return; }
  if(stopPending) return;
  bool valid=((b[0]==ARM || b[0]==CALIBRATE || b[0]==KEEPALIVE || b[0]==CLEAR_FAULT) && count==1) ||
             ((b[0]==SET_RPM || b[0]==SET_VQ) && count==3) ||
             ((b[0]==CONFIG || b[0]==SET_PI) && count==5) ||
             ((b[0]==SET_PARAM || b[0]==SET_ZERO) && count==4);
  if(!valid) return; // invalid packets never refresh watchdog
  for(int i=0;i<count;i++) mailbox[i]=b[i];
  pending=uint8_t(count);
}
void sendTelemetry() {
  uint8_t b[16]={}; bool cfg=configReadPending; configReadPending=false;
  uint8_t param=paramReadPending; paramReadPending=0;
  if(param) { b[0]=0xA7; b[1]=VERSION; b[2]=param; put16(b+3,publishedSettings[param]); Wire.write(b,16); return; }
  for(int i=0;i<16;i++) b[i]=cfg?cfgTx[i]:tx[i];
  Wire.write(b,16);
}

void gateOff() {
  // Hardware gate FIRST, before any library calls.
  digitalWrite(EN,LOW); digitalWrite(NSLP,LOW); digitalWrite(NRST,LOW);
  gateOn=false;
  if(libraryOK) {
    motor.disable(); motor.voltage.q=0; motor.voltage.d=0; motor.target=0;
    motor.PID_velocity.reset();
  }
  targetRPM=0; rampRPM=0; targetV=0; stallTracking=false; voltageMode=false;
}
void latch(uint8_t bits) {
  faults|=bits; gateOff(); calibrated=false; state=FAULT;
}
void stopMotor() {
  if(state==CALIBRATING) calibrated=false;
  gateOff();
  if(faults) state=FAULT;
  else if(!busMv) state=UNCONFIGURED;
  else state=calibrated?READY:UNCALIBRATED;
}
bool gateEnable() {
  if(!libraryOK || !sensorReady || !encoderValid || faults || stopPending) return false;
  digitalWrite(EN,LOW);
  motor.enable(); motor.voltage.q=0; motor.voltage.d=0;
  motor.setPhaseVoltage(0,0,0); // neutral while power stage held disabled
  digitalWrite(NRST,HIGH); digitalWrite(NSLP,HIGH);
  delay(3); // same wake-up delay as V2; EN remains low
  sampleEncoder();
  if(digitalRead(NFLT)==LOW) { latch(DRIVER); return false; }
  if(!encoderValid) { latch(ENCODER); return false; }
  if(stopPending) { stopMotor(); return false; }
  digitalWrite(EN,HIGH); gateOn=true;
  lastCommand=millis(); lastFOC=micros(); lastMotion=lastFOC;
  return true;
}
void applyConfig(uint16_t bus,uint16_t cap) {
  // 12 V bench supply or 4S pack. Cap at most 45% of the supply (sine PWM tops out at 50%).
  if(bus<8000 || bus>16800 || cap<100 || cap>MAX_CAP_MV || uint32_t(cap)*20>uint32_t(bus)*9) {
    latch(BAD_COMMAND); return;
  }
  bool busChanged=busMv!=bus;
  busMv=bus; capMv=cap;
  driver.voltage_power_supply=bus/1000.0f;
  driver.voltage_limit=driver.voltage_power_supply;
  motor.voltage_limit=cap/1000.0f;
  motor.voltage_sensor_align=min(cap,settings[5])/1000.0f;
  motor.PID_velocity.limit=motor.voltage_limit;
  if(busChanged) calibrated=false;
  state=calibrated?READY:UNCALIBRATED;
}

void applyParam(uint8_t id,uint16_t value) {
  if(state!=UNCONFIGURED && state!=UNCALIBRATED && state!=READY) return;
  if(id<1 || id>PARAM_COUNT || value<PARAM_MIN[id] || value>PARAM_MAX[id]) { latch(BAD_COMMAND); return; }
  settings[id]=value;
  motor.velocity_limit=settings[1]*RPM_TO_RAD;
  motor.PID_velocity.output_ramp=settings[3]/1000.0f;
  motor.LPF_velocity.Tf=settings[4]/1000.0f;
  if(busMv) motor.voltage_sensor_align=min(capMv,settings[5])/1000.0f;
}

void startCalibration() {
  if(state!=UNCALIBRATED && state!=READY) return;
  if(!sensorReady || !encoderValid) { latch(ENCODER); return; }
  calibrated=false; estimatedPP=0; calStage=0;
  if(!gateEnable()) return;
  state=CALIBRATING; calStart=millis();
  motor.setPhaseVoltage(0,motor.voltage_sensor_align,0);
}
// Nonblocking application alignment using the library's own phase-voltage
// primitive. Same physical principle as initFOC, but STOP and watchdog run
// on every pass. Use d-axis field at angle 0; zero = signed rotor angle * pp.
void serviceCalibration(uint32_t now) {
  const uint32_t t=now-calStart;
  const float v=motor.voltage_sensor_align;
  const uint32_t CAL_HOLD=settings[9], CAL_SWEEP=settings[10], CAL_SETTLE=settings[11], CAL_FINAL=settings[12];
  const uint32_t CAL_TOTAL=CAL_HOLD+2*CAL_SWEEP+CAL_SETTLE+CAL_FINAL;
  const uint32_t forwardEnd=CAL_HOLD+CAL_SWEEP;
  const uint32_t reverseStart=forwardEnd+CAL_SETTLE;
  const uint32_t reverseEnd=reverseStart+CAL_SWEEP;
  if(t<CAL_HOLD) { motor.setPhaseVoltage(0,v,0); return; }
  if(calStage==0) { calInitial=sensor.getAngle(); calStage=1; }
  if(t<forwardEnd) {
    motor.setPhaseVoltage(0,v,TAU*float(t-CAL_HOLD)/CAL_SWEEP); return;
  }
  if(t<reverseStart) { motor.setPhaseVoltage(0,v,0); return; }
  if(calStage==1) { calForward=sensor.getAngle(); calStage=2; }
  if(t<reverseEnd) {
    motor.setPhaseVoltage(0,v,TAU*(1.0f-float(t-reverseStart)/CAL_SWEEP)); return;
  }
  if(t<CAL_TOTAL) { motor.setPhaseVoltage(0,v,0); return; }
  calReturn=sensor.getAngle();
  float fwd=calForward-calInitial, rev=calForward-calReturn;
  float average=(fabsf(fwd)+fabsf(rev))*0.5f;
  estimatedPP=average>0.01f?TAU/average:0;
  // Require a forward and reverse excursion consistent with configured pp,
  // unlike stock alignment which may merely report a pole-pair warning.
  if(fwd*rev<=0 || fabsf(fabsf(fwd)*POLE_PAIRS-TAU)>settings[13]/1000.0f ||
     fabsf(fabsf(rev)*POLE_PAIRS-TAU)>settings[13]/1000.0f ||
     fabsf(calReturn-calInitial)>settings[14]/1000.0f) { latch(ALIGNMENT); return; }
  motor.sensor_direction=fwd>0?Direction::CW:Direction::CCW;
  float zero=fmodf(rawSign()*POLE_PAIRS*sensor.getMechanicalAngle(),TAU);
  motor.zero_electric_angle=zero<0?zero+TAU:zero;
  // Gate off BEFORE initFOC. Known direction/zero skip energized alignment.
  gateOff();
  if(!motor.initFOC()) { latch(ALIGNMENT); return; }
  gateOff(); sampleEncoder();
  if(!encoderValid) { latch(ENCODER); return; }
  calibrated=true; state=READY;
}

// SET_ZERO: [0x18, direction int8 (+1 CW / -1 CCW, as read back in the config
// packet), zero_electric_angle centidegrees u16 (0..35999, as read back)].
// Same final step as serviceCalibration: with direction and zero known,
// initFOC skips the energized alignment, so nothing moves.
void applyZero(int8_t dir,uint16_t zeroCd) {
  if(state!=UNCALIBRATED && state!=READY) return;
  if((dir!=1 && dir!=-1) || zeroCd>=36000) { latch(BAD_COMMAND); return; }
  if(!sensorReady || !encoderValid) { latch(ENCODER); return; }
  calibrated=false; estimatedPP=0;
  motor.sensor_direction=dir>0?Direction::CW:Direction::CCW;
  motor.zero_electric_angle=zeroCd*TAU/36000.0f;
  gateOff();
  if(!motor.initFOC()) { latch(ALIGNMENT); return; }
  gateOff(); sampleEncoder();
  if(!encoderValid) { latch(ENCODER); return; }
  calibrated=true; state=READY;
}

void processCommand() {
  uint8_t b[5], n; bool stop;
  noInterrupts(); stop=stopPending; stopPending=false; n=pending; pending=0;
  for(uint8_t i=0;i<n;i++) b[i]=mailbox[i]; interrupts();
  if(stop) { stopMotor(); return; }
  if(!n) return;
  if(b[0]==CLEAR_FAULT) {
    // No automatic restart; INIT needs reset. A later gateEnable checks nFAULT again.
    if(state==FAULT && !(faults&INIT) && libraryOK && sensorReady && encoderValid &&
       digitalRead(NFLT)==HIGH && isfinite(measuredRPM) && fabsf(measuredRPM)<5.0f) {
      gateOff(); faults=0; calibrated=false; state=busMv?UNCALIBRATED:UNCONFIGURED;
    }
    return;
  }
  if(faults) return;
  switch(b[0]) {
    case CONFIG:
      if(state==CALIBRATING || state==ARMED || state==RUNNING) { stopMotor(); return; }
      applyConfig(u16(b+1),u16(b+3)); return;
    case SET_PARAM: applyParam(b[1],u16(b+2)); return;
    case SET_PI:
      if(state!=READY && state!=UNCALIBRATED) return;
      // Gains encoded in thousandths, bounds are policy not tuning guarantees.
      if(u16(b+1)>1000 || u16(b+3)>10000) { latch(BAD_COMMAND); return; }
      kp=u16(b+1)/1000.0f; ki=u16(b+3)/1000.0f;
      motor.PID_velocity.P=kp; motor.PID_velocity.I=ki;
      motor.PID_velocity.reset(); return;
    case CALIBRATE: startCalibration(); return;
    case SET_ZERO: applyZero(int8_t(b[1]),u16(b+2)); return;
    case ARM:
      if(state==READY && calibrated && encoderValid) { state=ARMED; lastCommand=millis(); }
      return;
    case KEEPALIVE:
      if(state==CALIBRATING || state==ARMED) lastCommand=millis();
      return; // cannot keep a RUNNING motor alive without new drive commands
    case SET_RPM: case SET_VQ: {
      if((state!=ARMED && state!=RUNNING) || !calibrated) return;
      int16_t value=int16_t(u16(b+1));
      bool vmode=b[0]==SET_VQ;
      if((vmode && abs(int(value))>capMv) || (!vmode && abs(int(value))>settings[1]*10)) {
        latch(BAD_COMMAND); return;
      }
      if(!value) {
        // Zero is a supervised coast-idle, not a disarm. STOP still disarms.
        gateOff(); state=ARMED; lastCommand=millis(); return;
      }
      // Switch modes only with an explicit STOP and fresh ARM.
      if(state==RUNNING && vmode!=voltageMode) { stopMotor(); return; }
      if(state==ARMED) {
        voltageMode=vmode;
        motor.controller=vmode?MotionControlType::torque:MotionControlType::velocity;
        if(!gateEnable()) return;
        state=RUNNING;
      }
      if(vmode) targetV=value/1000.0f; else targetRPM=value/10.0f;
      lastCommand=millis(); return;
    }
    default: return;
  }
}

void safety(uint32_t now) {
  if(faults) return;
  if(state==CALIBRATING || state==RUNNING || state==ARMED) {
    if(now-lastCommand>=TIMEOUT_MS) { latch(WATCHDOG); return; }
  }
  if(sensorReady && !encoderValid) { latch(ENCODER); return; }
  if(gateOn && digitalRead(NFLT)==LOW) { latch(DRIVER); return; }
  if(gateOn && (!isfinite(measuredRPM) || fabsf(measuredRPM)>OVERSPEED_RPM)) { latch(OVERSPEED); return; }
  if(state==RUNNING && (!isfinite(motor.voltage.q) || fabsf(motor.voltage.q)>motor.voltage_limit+0.001f || !isfinite(motor.voltage.d))) { latch(BAD_COMMAND); return; }
  float stallThreshold=max(0.10f,capMv/1000.0f*settings[7]/1000.0f);
  if(state!=RUNNING || fabsf(motor.voltage.q)<stallThreshold ||
     (!voltageMode && fabsf(rampRPM)<5.0f)) { stallTracking=false; return; }
  float position=sensor.getAngle();
  if(!stallTracking || fabsf(position-stallPosition)>=settings[8]*TAU/36000.0f) {
    stallTracking=true; stallStart=now; stallPosition=position;
  } else if(now-stallStart>=settings[6]) latch(STALL);
}
void publish() {
  uint8_t b[16]={0xA5,VERSION,uint8_t(state),faults};
  put16(b+4,angleCd);
  put16(b+6,uint16_t(scaled16(measuredRPM,10)));
  put16(b+8,uint16_t(scaled16(targetRPM,10)));
  put16(b+10,uint16_t(scaled16(state==RUNNING?motor.voltage.q*rawSign():0,1000)));
  int64_t counts=0;
  if(sensorReady) counts=int64_t(sensor.getFullRotations())*4096+
       int32_t(sensor.getMechanicalAngle()*4096.0f/TAU);
  if(counts>INT32_MAX) counts=INT32_MAX;
  if(counts<INT32_MIN) counts=INT32_MIN;
  put32(b+12,uint32_t(int32_t(counts)));
  // config: header/version, status bits, calibrated direction, bus/cap,
  // electrical zero cd, estimated pp x100, PI gains x1000.
  uint8_t c[16]={0xA6,VERSION,uint8_t((encoderValid?1:0)|(calibrated?2:0)|(gateOn?4:0)|(libraryOK?8:0)|(voltageMode?16:0)),
                 uint8_t(calibrated?int8_t(motor.sensor_direction):0)};
  put16(c+4,busMv); put16(c+6,capMv);
  put16(c+8,calibrated?uint16_t(motor.zero_electric_angle*36000.0f/TAU):0);
  put16(c+10,uint16_t(scaled16(estimatedPP,100)));
  put16(c+12,uint16_t(scaled16(kp,1000))); put16(c+14,uint16_t(scaled16(ki,1000)));
  noInterrupts(); for(int i=0;i<16;i++) { tx[i]=b[i]; cfgTx[i]=c[i]; }
  for(int i=1;i<=PARAM_COUNT;i++) publishedSettings[i]=settings[i]; interrupts();
}

void setup() {
  const uint32_t pins[]={EN,NSLP,NRST,U,V,W};
  for(uint32_t pin:pins) { digitalWrite(pin,LOW); pinMode(pin,OUTPUT); digitalWrite(pin,LOW); }
  pinMode(NFLT,INPUT_PULLUP);
  __HAL_RCC_AFIO_CLK_ENABLE(); __HAL_AFIO_REMAP_SWJ_NOJTAG();
  driver.voltage_power_supply=12; driver.voltage_limit=12; driver.pwm_frequency=20000;
  if(driver.init()) {
    motor.linkDriver(&driver); motor.linkSensor(&sensor);
    motor.torque_controller=TorqueControlType::voltage;
    motor.controller=MotionControlType::velocity;
    motor.foc_modulation=FOCModulationType::SinePWM;
    motor.voltage_limit=MAX_CAP_MV/1000.0f;
    motor.voltage_sensor_align=ALIGN_CAP_MV/1000.0f;
    motor.velocity_limit=settings[1]*RPM_TO_RAD;
    motor.PID_velocity.P=kp; motor.PID_velocity.I=ki; motor.PID_velocity.D=0;
    motor.PID_velocity.output_ramp=settings[3]/1000.0f; motor.LPF_velocity.Tf=settings[4]/1000.0f;
    sensor.min_elapsed_time=0.004f;
    // init() has delays and enables its logical driver, but EN, RESET, SLEEP
    // are held LOW independently. No energized initialization on boot.
    libraryOK=motor.init()!=0;
  }
  gateOff(); if(!libraryOK) latch(INIT);
  Wire.setSDA(SDA_PIN); Wire.setSCL(SCL_PIN);
  Wire.begin(ADDRESS,false,false);
  // Set TIM2 remap after I2C and TIM1 setup, preserving I2C remap.
  initEncoderCapture();
  Wire.onReceive(receiveCommand); Wire.onRequest(sendTelemetry);
  publish();
}
void loop() {
  sampleEncoder();
  if(!sensorReady && encoderValid) { sensor.init(); sensorReady=encoderValid; }
  // Check old command expiry before accepting a new command.
  safety(millis()); processCommand(); safety(millis());
  uint32_t now=micros();
  if(sensorReady && encoderValid && now-lastFOC>=FOC_US) {
    lastFOC=now;
    if(state==RUNNING) motor.loopFOC(); else sensor.update();
    if(state==CALIBRATING) serviceCalibration(millis());
  }
  now=micros();
  if(sensorReady && encoderValid && now-lastMotion>=MOTION_US) {
    float dt=min((now-lastMotion)*1e-6f,0.02f); lastMotion=now;
    if(state==RUNNING) {
      if(voltageMode) {
        float rawV=motor.voltage.q*rawSign();
        motor.move(rawSign()*approach(rawV,targetV,settings[3]/1000.0f*dt));
      } else {
        rampRPM=approach(rampRPM,targetRPM,settings[2]*dt);
        motor.move(rawSign()*rampRPM*RPM_TO_RAD);
      }
      measuredRPM=rawSign()*motor.shaft_velocity/RPM_TO_RAD;
    } else {
      // Raw sensor velocity outside RUNNING, including during calibration.
      float rawRPM=sensor.getVelocity()/RPM_TO_RAD;
      measuredRPM+=(rawRPM-measuredRPM)*dt/(settings[4]/1000.0f+dt);
    }
  }
  safety(millis());
  if(millis()-lastPub>=PUB_MS) { lastPub=millis(); publish(); }
}
