#include <stdio.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

// ================= הגדרות זווית ואיזון =================
constexpr int SERVO_FLAT      = 135;   // זווית אופקית מאוזנת
constexpr int MAX_TILT        = 45;    // טווח תנועה מלא לשני הצדדים (90° עד 180°)
constexpr float BEAM_CENTER   = 18.5f; // נקודת איזון רחוקה מהחיישן (קדמת הכדור ב-18.5 ס"מ)
constexpr float MAX_DETECT_CM = 25.5f; // קליטת כדור עד 25.5 ס"מ (מתעלם מהמעצור הרחוק)

constexpr float KP = 2.8f;             // כוח תגובה להחזרה למרכז
constexpr float KI = 0.65f;            // תיקון עדין ליישור הקורה ודחיפה מהקצה הרחוק
constexpr float KD = 1.45f;            // בלימה לעצירה יציבה ב-18.5 ס"מ
// ========================================================

constexpr gpio_num_t TRIG_PIN  = GPIO_NUM_18;
constexpr gpio_num_t ECHO_PIN  = GPIO_NUM_19;
constexpr gpio_num_t SERVO_PIN = GPIO_NUM_2;

float absFloat(float x) {
    return (x < 0.0f) ? -x : x;
}

void setupHardware() {
    gpio_reset_pin(TRIG_PIN);
    gpio_set_direction(TRIG_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(TRIG_PIN, 0);

    gpio_reset_pin(ECHO_PIN);
    gpio_set_direction(ECHO_PIN, GPIO_MODE_INPUT);

    ledc_timer_config_t timer_conf = {};
    timer_conf.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_conf.timer_num = LEDC_TIMER_0;
    timer_conf.duty_resolution = LEDC_TIMER_16_BIT;
    timer_conf.freq_hz = 50;
    timer_conf.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&timer_conf);

    ledc_channel_config_t channel_conf = {};
    channel_conf.speed_mode = LEDC_LOW_SPEED_MODE;
    channel_conf.channel = LEDC_CHANNEL_0;
    channel_conf.timer_sel = LEDC_TIMER_0;
    channel_conf.gpio_num = SERVO_PIN;
    channel_conf.duty = 0;
    channel_conf.hpoint = 0;
    ledc_channel_config(&channel_conf);
}

void setServoAngle(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    uint32_t pulse_us = 500 + ((angle * 2000) / 180);
    uint32_t duty = (pulse_us * 65535) / 20000;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

float measureCm() {
    int64_t waitStart = esp_timer_get_time();
    while (gpio_get_level(ECHO_PIN) == 1) {
        if ((esp_timer_get_time() - waitStart) > 15000) return -1.0f;
    }

    gpio_set_level(TRIG_PIN, 0);
    esp_rom_delay_us(2);
    gpio_set_level(TRIG_PIN, 1);
    esp_rom_delay_us(10);
    gpio_set_level(TRIG_PIN, 0);

    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(ECHO_PIN) == 0) {
        if ((esp_timer_get_time() - t0) > 10000) return -1.0f;
    }
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(ECHO_PIN) == 1) {
        if ((esp_timer_get_time() - start) > 10000) return -1.0f;
    }
    return ((esp_timer_get_time() - start) * 0.0343f) / 2.0f;
}

extern "C" void app_main(void) {
    setupHardware();
    int currentAngle = SERVO_FLAT;
    setServoAngle(currentAngle);
    vTaskDelay(pdMS_TO_TICKS(500));

    const int minAngle = (SERVO_FLAT - MAX_TILT < 0) ? 0 : (SERVO_FLAT - MAX_TILT);
    const int maxAngle = (SERVO_FLAT + MAX_TILT > 180) ? 180 : (SERVO_FLAT + MAX_TILT);

    float lastBallCm = BEAM_CENTER;
    float candidateCm = BEAM_CENTER;
    float lastError = 0.0f;
    float integral = 0.0f;
    float filteredD = 0.0f;
    bool hasBall = false;
    int blindZoneCount = 0;
    int emptyCount = 0;
    int glitchSkipCount = 0;
    int stableNewBallCount = 0;
    int64_t lastTime = esp_timer_get_time();

    while (true) {
        int64_t now = esp_timer_get_time();
        float dt = (now - lastTime) / 1000000.0f;
        if (dt < 0.005f) dt = 0.02f;
        lastTime = now;

        float rawCm = measureCm();
        float cm = rawCm;

        // 1. הכדור באזור הקרוב לחיישן (< 4.5 ס"מ) -> הרמה מלאה מיידית
        if (rawCm > 0.0f && rawCm < 4.5f) {
            cm = 1.0f;
            hasBall = true;
            blindZoneCount = 0;
            emptyCount = 0;
            glitchSkipCount = 0;
            if (integral < 0.0f) integral = 0.0f;
        }
        // 2. הגנת שטח מת והד כפול: הכדור היה בצד הקרוב (< 11 ס"מ) ופתאום קפץ או נעלם
        else if (hasBall && lastBallCm < 11.0f &&
                 (rawCm <= 0.0f || (rawCm - lastBallCm) > 6.5f) &&
                 blindZoneCount < 40) {
            cm = 1.0f;
            blindZoneCount++;
            emptyCount = 0;
            if (integral < 0.0f) integral = 0.0f;
        }
        // 3. קורה ריקה (מעל 25.5 ס"מ או ללא קריאה) -> חזרה חלקה לאופקי
        else if (rawCm <= 0.0f || rawCm > MAX_DETECT_CM) {
            stableNewBallCount = 0;
            emptyCount++;
            if (emptyCount >= 8) {
                hasBall = false;
                lastBallCm = BEAM_CENTER;
                blindZoneCount = 0;
                glitchSkipCount = 0;
                integral = 0.0f;
                filteredD = 0.0f;
                lastError = 0.0f;

                if (currentAngle < SERVO_FLAT) {
                    currentAngle += 3;
                    if (currentAngle > SERVO_FLAT) currentAngle = SERVO_FLAT;
                } else if (currentAngle > SERVO_FLAT) {
                    currentAngle -= 3;
                    if (currentAngle < SERVO_FLAT) currentAngle = SERVO_FLAT;
                }
                setServoAngle(currentAngle);
                printf("Empty (Raw: %.1f cm) | Angle: %d\n", rawCm, currentAngle);
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        // 4. זיהוי הנחת כדור חדש על קורה ריקה (דורש 3 קריאות עקביות כדי למנוע זיופי מגע)
        else if (!hasBall) {
            emptyCount = 0;
            if (stableNewBallCount == 0 || absFloat(rawCm - candidateCm) < 3.0f) {
                candidateCm = rawCm;
                stableNewBallCount++;
            } else {
                candidateCm = rawCm;
                stableNewBallCount = 1;
            }

            if (stableNewBallCount < 3) {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }

            hasBall = true;
            cm = rawCm;
            lastBallCm = cm;
            lastError = BEAM_CENTER - cm;
            filteredD = 0.0f;
            integral = 0.0f;
        }
        // 5. סינון קפיצת רעש רגעית של פריים בודד באמצע הקורה
        else if (absFloat(rawCm - lastBallCm) > 6.5f && glitchSkipCount < 4) {
            cm = lastBallCm;
            glitchSkipCount++;
            emptyCount = 0;
        }
        // 6. קריאה תקינה של הכדור
        else {
            blindZoneCount = 0;
            emptyCount = 0;
            glitchSkipCount = 0;
        }

        lastBallCm = cm;
        float error = BEAM_CENTER - cm;

        // צבירת תיקון עדין בכל הטווח הפעיל (כולל דחיפה מהקצה הרחוק)
        if (error > -12.0f && error < 12.0f) {
            integral += error * dt;
            if (integral > 20.0f) integral = 20.0f;
            if (integral < -20.0f) integral = -20.0f;
        }

        float rawD = (error - lastError) / dt;
        if (rawD > 75.0f) rawD = 75.0f;
        if (rawD < -75.0f) rawD = -75.0f;
        filteredD = (0.55f * filteredD) + (0.45f * rawD);
        lastError = error;

        // תגבור דחייה מתחת ל-10 ס"מ כדי שהכדור לעולם לא יגיע לחיישן
        float nearBoost = (cm < 10.0f) ? ((10.0f - cm) * 2.2f) : 0.0f;

        int output = static_cast<int>((KP * error) + (KI * integral) + (KD * filteredD) + nearBoost);
        int targetAngle = SERVO_FLAT + output;
        if (targetAngle < minAngle) targetAngle = minAngle;
        if (targetAngle > maxAngle) targetAngle = maxAngle;

        currentAngle = targetAngle;
        setServoAngle(currentAngle);
        printf("Dist: %.1f cm (Target: %.1f) | Angle: %d\n", cm, BEAM_CENTER, currentAngle);

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
