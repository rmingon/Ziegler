// Heater on pin 9 through a MOSFET.
// 10k NTC (B 3950) between A0 and GND, 10k pull-up to 5V.
// Open the serial plotter to watch the tune.

#include <ziegler.h>

const int HEATER = 9;
const float SETPOINT = 80;       // °C
const float MAX_TEMP = 150;
const unsigned long PERIOD = 100;   // ms

zg_pid pid;
zg_tune tune;
bool tuning = true;
unsigned long last;

float readTemp()
{
    float adc = analogRead(A0);
    float r = adc / (1023 - adc);    // thermistor / pull-up
    return 1 / (1 / 298.15 + log(r) / 3950) - 273.15;
}

void setHeater(float out)
{
    analogWrite(HEATER, out * 2.55);
    // with a solid state relay, use a 2 s window instead:
    // digitalWrite(HEATER, millis() % 2000 < out * 20);
}

void setup()
{
    Serial.begin(115200);
    pinMode(HEATER, OUTPUT);

    zg_pid_init(&pid, 0, 0, 0, 0, 100);
    // relay between 0 and 100 %, 1 °C of hysteresis, give up after 30 min
    zg_tune_start(&tune, SETPOINT, 50, 50, 1, 1800);
}

void loop()
{
    if (millis() - last < PERIOD)
        return;
    last += PERIOD;

    float dt = PERIOD / 1000.0;
    float temp = readTemp();
    float out = 0;

    // sensor unplugged, shorted or heater stuck on
    if (!(temp > 0 && temp < MAX_TEMP)) {
        setHeater(0);
        return;
    }

    if (tuning) {
        int r = zg_tune_update(&tune, temp, dt, &out);
        if (r == ZG_DONE) {
            zg_tune_apply(&tune, ZG_ZN_PI, &pid);
            Serial.print("# kp "); Serial.print(pid.kp);
            Serial.print(" ki "); Serial.print(pid.ki, 4);
            Serial.print(" kd "); Serial.println(pid.kd);
        }
        if (r == ZG_FAILED) {
            Serial.println("# tune failed");
            out = 0;
        }
        tuning = r == ZG_RUNNING;
    } else {
        out = zg_pid_update(&pid, SETPOINT, temp, dt);
    }
    setHeater(out);

    Serial.print(temp);
    Serial.print(' ');
    Serial.println(out);
}
