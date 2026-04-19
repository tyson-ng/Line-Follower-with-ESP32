from machine import Pin, PWM, ADC
import time

sensor_pins = [32, 35, 34, 39, 36]
sensors = []

for pin_num in sensor_pins:
    adc = ADC(Pin(pin_num))
    adc.atten(ADC.ATTN_11DB) 
    adc.width(ADC.WIDTH_12BIT)
    sensors.append(adc)

PWMA = PWM(Pin(13), freq=1000) 
PWMB = PWM(Pin(33), freq=1000) 
AIN1 = Pin(12, Pin.OUT)
AIN2 = Pin(14, Pin.OUT)
BIN1 = Pin(26, Pin.OUT)
BIN2 = Pin(25, Pin.OUT)
STBY = Pin(27, Pin.OUT)

led = Pin(2, Pin.OUT)
led.value(0)

STBY.value(1)

sensorNumber = 5
thresholds = [1250, 1100, 1130, 1250, 980]
sumSensor = 0
sumWeight = 0

sensorA = [0] * sensorNumber
sensorD = [0] * sensorNumber

weightValue = [-30, -10, 0, 10, 30]

direction = "straight"
bitSensor = 0

currPos = 0.0
cenPos = 0.0        
last_eCurr = 0.0    

ePrev = 0.0
eCurr = 0.0
eSum = 0.0
PID_val = 0.0
dE = 0.0

base_speed = 150    
turnSpeed = 150

move_forward_time = 50

P_gain = 8.0
I_gain = 0.0
D_gain = 60.0

def constrain(val, min_val, max_val):
    return max(min_val, min(val, max_val))

def set_motor_pwm(pwm_obj, value):
    duty = int((value / 255.0) * 65535)
    pwm_obj.duty_u16(duty)

def motor(LPWM, RPWM):
    LPWM = constrain(LPWM, -255, 255)
    RPWM = constrain(RPWM, -255, 255)

    if LPWM >= 0:
        AIN1.value(1); AIN2.value(0)
    else:
        AIN1.value(0); AIN2.value(1)

    if RPWM >= 0:
        BIN1.value(0); BIN2.value(1)
    else:
        BIN1.value(1); BIN2.value(0)

    set_motor_pwm(PWMA, abs(LPWM))
    set_motor_pwm(PWMB, abs(RPWM))

def stop_robot():
    motor(0, 0)

def turnLeft():
    motor(-turnSpeed, turnSpeed)

def turnRight():
    motor(turnSpeed, -turnSpeed)

def move_forward(duration_ms):
    motor(base_speed, base_speed)
    time.sleep_ms(duration_ms)

def read_black_line():
    global sumSensor, sumWeight, sensorA, sensorD, bitSensor
    
    sumSensor = 0
    sumWeight = 0
    bitSensor = 0

    for i in range(sensorNumber):
        sensorA[i] = sensors[i].read()
        
        sensorD[i] = 0 if sensorA[i] < thresholds[i] else 1 
        
        sumSensor += sensorD[i]
        sumWeight += sensorD[i] * weightValue[i]
        
        bitSensor = (bitSensor << 1) | sensorD[i]

def control_logic(Kp, Ki, Kd):
    global currPos, eCurr, dE, eSum, PID_val, ePrev, last_eCurr, direction

    if bitSensor in [0b11000, 0b11100, 0b11110]: 
        direction = "left"
    elif bitSensor in [0b00011, 0b00111, 0b01111]: 
        direction = "right"

    if bitSensor == 31:
        led.value(0)
        stop_robot()
        return 

    if bitSensor == 0:
        led.value(0)
        if last_eCurr < 0: 
            turnRight()
        else:              
            turnLeft()
        return 
                
    elif sumSensor > 0:
        led.value(1)
        currPos = sumWeight / sumSensor
        eCurr = cenPos - currPos
        
        last_eCurr = eCurr 

        dE = eCurr - ePrev
        eSum += eCurr
        
        eSum = constrain(eSum, -100, 100)
        
        PID_val = Kp * eCurr + Kd * dE + Ki * eSum
        
        current_base_speed = base_speed
        if abs(eCurr) >= 15:  
            current_base_speed = int(base_speed * 0.5)
        
        leftSpeed = int(current_base_speed - PID_val)
        rightSpeed = int(current_base_speed + PID_val)

        ePrev = eCurr
        motor(leftSpeed, rightSpeed)

def main():
    try:
        while True:
            read_black_line()
            control_logic(P_gain, I_gain, D_gain)
            time.sleep_ms(5)
            
    except KeyboardInterrupt:
        stop_robot()
        STBY.value(0)

if __name__ == "__main__":
    main()
