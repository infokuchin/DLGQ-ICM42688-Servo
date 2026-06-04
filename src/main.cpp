#include <Arduino.h>
#include <Wire.h>
#include <SCServo.h>              // Библиотека workloads/SCServo
#include "ICM42688.h"             // Библиотека ICM-42688 от Inhwan Wee (v1.1.0)

// Физические пины для вашей платы ESP32-S3
#define PIN_SERVO_TX 17
#define PIN_SERVO_RX 18
#define SERVO_ID 1

// Глобальные флаги срабатывания защитных ограничителей
volatile bool flag_limit_th2_right = false;
volatile bool flag_limit_th2_left = false;
volatile bool flag_limit_th1_right = false;
volatile bool flag_limit_th1_left = false;

// Создание объектов периферии
SMS_STS stServo;
ICM42688 icmSensor(Wire, 0x69); 

// =========================================================================
// 🛠 НАСТРОЙКА АБСОЛЮТНЫХ ФИЗИЧЕСКИХ КОНСТАНТ РОБОТА
// =========================================================================
// 1. Поставьте первое плечо строго вертикально вверх и посмотрите сырое значение RAW_Servo_Pos. 
// Впишите полученное число сюда (например, 2815.0f вместо 2048.0f):
const float SERVO_VERTICAL_RAW_POS = 3153.0f; //2048.0f; 

// 2. Калибровочные коэффициенты для датчика ICM-42688-P
const float GYRO_X_OFFSET = 0.0000f;          // Смещение гироскопа (в рад/с)
const float IMU_MOUNT_ANGLE_OFFSET = 0.0000f;  // Перекос монтажа платы на стрежне (в радианах)
// =========================================================================

// --- НАСТРОЙКА DLQR И ТАКТИРОВАНИЯ ---
const float dt = 0.005f; // Такт контроллера строго 5 мс (200 Гц)
const float X_REF_BASE[] = {PI / 2.0f, 0.0f, 0.0f, 0.0f}; // Идеальная вертикаль вверх

// 7D вектор оптимальных коэффициентов Дискретного LQR
//const float K_DLQR[] = {-54.21f, -41.05f, -3.12f, -2.45f, 0.12f, 0.08f, 0.03f}; 
// ИСПРАВЛЕНО: Новые коэффициенты DLQR под вес 50г/230г и длины 45см/20 cm!
const float K_DLQR[] = {-58.41f, -145.83f, -7.21f, -4.56f, 0.42f, 0.21f, 0.05f}; 

// Кольцевой буфер памяти задержки (State Augmentation)
float u_memory[] = {0.0f, 0.0f, 0.0f}; 

// Глобальные переменные состояния системы
float th1 = PI / 2.0f; 
float th2 = 0.0f;
float dth1 = 0.0f;
float dth2 = 0.0f;
float current_u_speed = 0.0f; 

// Параметр комплементарного фильтра нижнего звена
const float alpha_filter = 0.98f; 

// Мьютекс для безопасного обмена данными между ядрами Core 0 и Core 1
SemaphoreHandle_t xDataMutex;

// Перевод физической скорости (рад/с) в шаги workloads/SCServo
int16_t radsToServoSteps(float rad_s) {
    rad_s = constrain(rad_s, -15.0f, 15.0f); 
    return (int16_t)(rad_s * 50.0f); 
}

// Высокоприоритетный поток управления реального времени (Выполняется на Core 0 / 200 Гц)
void ControlTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(5); 

    while (true) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        float local_th1 = th1;
        float local_dth1 = dth1;
        float local_th2 = th2;
        float local_dth2 = dth2;

        // --- 1. ОПРОС ЭНКОДЕРА ВЕРХНЕГО ШАРНИРА (ST3215) ---
        int16_t servo_pos = stServo.ReadPos(SERVO_ID);
        int16_t servo_spd = stServo.ReadSpeed(SERVO_ID); 
        
        if (servo_pos >= 0 && servo_spd != -1) {
            float th1_raw = ((float)servo_pos / 4095.0f) * 2.0f * PI; 
            float th1_zero = (SERVO_VERTICAL_RAW_POS / 4095.0f) * 2.0f * PI;
            
            float th1_diff = atan2(sin(th1_raw - th1_zero), cos(th1_raw - th1_zero));
            
            local_th1 = (PI / 2.0f) + th1_diff;
            local_dth1 = ((float)servo_spd / 50.0f); 
        } else {
            continue; 
        }

        // --- 2. АБСОЛЮТНЫЙ ОПРОС НИЖНЕГО ШАРНИРА (ICM-42688-P) ---
        icmSensor.getAGT(); 

        float gyroX_deg_s = icmSensor.gyrX() - GYRO_X_OFFSET;
        float gyroX = gyroX_deg_s * (PI / 180.0f);
        
        float ax = icmSensor.accX(); 
        ax = constrain(ax, -1.0f, 1.0f); 
        
        float acc_angle_raw = asin(ax);
        
        if (acc_angle_raw > PI / 2.0f)  acc_angle_raw -= PI;
        if (acc_angle_raw < -PI / 2.0f) acc_angle_raw += PI;
        
        float acc_angle = acc_angle_raw - IMU_MOUNT_ANGLE_OFFSET;
        
        local_th2 = alpha_filter * (local_th2 + gyroX * dt) + (1.0f - alpha_filter) * acc_angle;
        local_dth2 = gyroX; 

            // --- 3. ВЫЧИСЛЕНИЕ УПРАВЛЕНИЯ С ПОМОЩЬЮ ДИСКРЕТНОГО LQR ---
        float e0 = local_th1 - X_REF_BASE[0]; 
        float e1 = local_th2 - X_REF_BASE[1];
        float e2 = local_dth1 - X_REF_BASE[2];
        float e3 = local_dth2 - X_REF_BASE[3];

        e0 = atan2(sin(e0), cos(e0));
        e1 = atan2(sin(e1), cos(e1));

        // Калибровочные множители под физический вес 50г/230г
        const float G_ANGLE = 1.00f;  
        const float G_SPEED = 1.00f;  

        // Вычисляем du по LQR
        float du = -( (K_DLQR[0] * G_ANGLE) * e0 + 
                      (K_DLQR[1] * G_ANGLE) * e1 + 
                      (K_DLQR[2] * G_SPEED) * e2 + 
                      (K_DLQR[3] * G_SPEED) * e3 +
                       K_DLQR[4] * u_memory[0] + 
                       K_DLQR[5] * u_memory[1] + 
                       K_DLQR[6] * u_memory[2] );

        // Ограничение максимального ускорения привода
        du = constrain(du, -600.0f, 600.0f);
        
        // Интегрируем ускорение в скорость привода
        current_u_speed += du * dt;

                // =========================================================================
        // 🔒 СИСТЕМА ДЕТЕКЦИИ ОГРАНИЧИТЕЛЕЙ (Anti-Windup с флагами диагностики)
        // =========================================================================
        float max_allowable_speed = 15.0f;
        float min_allowable_speed = -15.0f;

        // Сбрасываем флаги перед проверкой на текущем такте
        flag_limit_th2_right = false;
        flag_limit_th2_left = false;
        flag_limit_th1_right = false;
        flag_limit_th1_left = false;

        // 1. Детектор удара НИЖНЕГО (пассивного) звена об ограничители (~18-20 градусов)
        float th2_deg = local_th2 * 180.0f / PI;
        float th2_speed_abs = abs(local_dth2); 

        if (th2_deg > 18.0f && th2_speed_abs < 0.05f) {
            max_allowable_speed = 0.0f; 
            flag_limit_th2_right = true; // Маятник лег на правый упор
        }
        if (th2_deg < -18.0f && th2_speed_abs < 0.05f) {
            min_allowable_speed = 0.0f; 
            flag_limit_th2_left = true;  // Маятник лег на левый упор
        }

        // 2. Защита ВЕРХНЕГО (активного) звена от вылета за горизонтальные лимиты (+-90 градусов)
        float th1_deviation = atan2(sin(local_th1 - (PI / 2.0f)), cos(local_th1 - (PI / 2.0f)));
        if (th1_deviation > (PI / 2.0f)) {
            max_allowable_speed = 0.0f;
            flag_limit_th1_right = true; // Сервопривод уперся справа (+90)
        }
        if (th1_deviation < -(PI / 2.0f)) {
            min_allowable_speed = 0.0f;
            flag_limit_th1_left = true;  // Сервопривод уперся слева (-90)
        }

        // Жестко ограничиваем скорость
        current_u_speed = constrain(current_u_speed, min_allowable_speed, max_allowable_speed);
        // =========================================================================


        u_memory[2] = u_memory[1];
        u_memory[1] = u_memory[0];
        u_memory[0] = current_u_speed;

        // --- 4. ОТПРАВКА КОМАНДЫ НА ПРИВОД С ИНВЕРСИЕЙ ЗНАКА СКОРОСТИ ---
        int16_t servo_step_speed = radsToServoSteps(-current_u_speed); 
        stServo.WriteSpe(SERVO_ID, servo_step_speed); 
           


        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
            th1 = local_th1;
            dth1 = local_dth1;
            th2 = local_th2;
            dth2 = local_dth2;
            xSemaphoreGive(xDataMutex);
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000); 
    Serial.println("\n[СТАРТ] Инициализация абсолютной автоматической системы...");

    xDataMutex = xSemaphoreCreateMutex();

    Serial2.begin(1000000, SERIAL_8N1, PIN_SERVO_RX, PIN_SERVO_TX);
    stServo.pSerial = &Serial2;
    delay(100);

    stServo.unLockEprom(SERVO_ID);
    stServo.WheelMode(SERVO_ID); 
    stServo.LockEprom(SERVO_ID);
    delay(100);

    Wire.begin();
    Wire.setClock(400000); 
    
    if (icmSensor.begin() < 0) {
        Serial.println("Критическая ошибка! Датчик ICM-42688-P не обнаружен!");
        while (1); 
    }
    
    xTaskCreatePinnedToCore(ControlTask, "DLQR_Control_Task", 8192, NULL, 10, NULL, 0);
    Serial.println("[ГОТОВНОСТЬ] Настройка setup() завершена. Контроллер готов к подбору коэффициентов.");
}

void loop() {
    static uint32_t lastPlotTime = 0;
    if (millis() - lastPlotTime > 100) {
        lastPlotTime = millis();
        
        float t1_err_deg = 0, t2_deg = 0, current_u = 0;
        bool l_th2_r = false, l_th2_l = false, l_th1_r = false, l_th1_l = false;

        // Забираем данные и флаги под защитой мьютекса
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            t1_err_deg = (th1 - (PI / 2.0f)) * 180.0f / PI;
            t2_deg = th2 * 180.0f / PI;
            current_u = current_u_speed;
            
            // Копируем локальные копии флагов для безопасного вывода
            l_th2_r = flag_limit_th2_right;
            l_th2_l = flag_limit_th2_left;
            l_th1_r = flag_limit_th1_right;
            l_th1_l = flag_limit_th1_left;
            xSemaphoreGive(xDataMutex);
        }

        // 1. Вывод данных для графиков в Serial Plotter
        int16_t raw_servo_pos = stServo.ReadPos(SERVO_ID);
        Serial.print("RAW_Servo_Pos:"); Serial.print(raw_servo_pos); Serial.print("\t");
        Serial.print("Error_Link_th1_deg:"); Serial.print(t1_err_deg); Serial.print("\t");
        Serial.print("Error_Link_th2_deg:"); Serial.print(t2_deg); Serial.print("\t");
        Serial.print("Control_Speed_u:"); Serial.print(current_u); Serial.print("\t");
        
        // Добавляем цифровой график срабатывания лимитов (0 - все ок, 10 - сработал лимит)
        int limit_graph_val = (l_th2_r || l_th2_l || l_th1_r || l_th1_l) ? 10 : 0;
        Serial.print("Limit_Active_Indicator:"); Serial.println(limit_graph_val);

        // 2. Текстовые предупреждения в Serial Monitor (выводятся только при сработке)
        if (l_th2_r) Serial.println("[⚠️ ДИДГНОСТИКА] Нижнее звено уперлось в ПРАВЫЙ ограничитель (~20°). Скорость мотора заблокирована.");
        if (l_th2_l) Serial.println("[⚠️ ДИДГНОСТИКА] Нижнее звено уперлось в ЛЕВЫЙ ограничитель (~-20°). Скорость мотора заблокирована.");
        if (l_th1_r) Serial.println("[⛔ ЗАЩИТА] МЕХАНИЧЕСКИЙ ЛИМИТ: Верхний рычаг достиг +90°. Вращение вправо отключено.");
        if (l_th1_l) Serial.println("[⛔ ЗАЩИТА] МЕХАНИЧЕСКИЙ ЛИМИТ: Верхний рычаг достиг -90°. Вращение влево отключено.");

        // ⚠️ АВАРИЙНЫЙ ПРОГРАММНЫЙ ПРЕДОХРАНИТЕЛЬ
        if (abs(t1_err_deg) < 45.0f && abs(t2_deg) > 45.0f) {
            stServo.WriteSpe(SERVO_ID, 0); 
            Serial.println("\n!!! АВАРИЙНЫЙ ОСТАНОВ: ПРЕВЫШЕН КРИТИЧЕСКИЙ УГОЛ БАЛАНСА !!!");
            while(1) {
                stServo.WriteSpe(SERVO_ID, 0); 
                delay(100);
            }
        }
    }
}
