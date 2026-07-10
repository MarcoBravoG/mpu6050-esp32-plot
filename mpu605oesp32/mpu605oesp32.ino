#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// Objeto del MPU6050
Adafruit_MPU6050 mpu;

// Variables globales para almacenar datos
float currentRoll = 0.0;
float currentPitch = 0.0;
float currentYaw = 0.0;

// Variables para el filtro
float filtroRoll = 0.0;
float filtroPitch = 0.0;
const float alpha = 0.1; // Factor de suavizado para el filtro

// Variables para el filtro complementario (gyro + accelerometer)
float gyroRoll = 0.0;
float gyroPitch = 0.0;
float gyroYaw = 0.0;
unsigned long lastTime = 0;

void setup() {
  Serial.begin(115200);

  // Configuración del MPU6050
  Serial.println("Inicializando MPU6050...");
  if (!mpu.begin()) {
    Serial.println("Fallo al encontrar el MPU6050. Verifica las conexiones!");
    while (1) {
      delay(10);
    }
  }
  
  // Configurar el rango del acelerómetro y giroscopio
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  
  Serial.println("MPU6050 encontrado y listo!");
  
  // El Serial Plotter solo necesita números, no encabezados
  // pero puedes dejar un comentario para referencia
  
  lastTime = millis();
}

void loop() {
  // Lectura del MPU6050
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Calcular ángulos desde el acelerómetro
  float accel_x = a.acceleration.x;
  float accel_y = a.acceleration.y;
  float accel_z = a.acceleration.z;

  float roll_rad = atan2(accel_y, sqrt(accel_x * accel_x + accel_z * accel_z));
  float pitch_rad = atan2(-accel_x, sqrt(accel_y * accel_y + accel_z * accel_z));

  float accelRoll = roll_rad * 180.0 / PI;
  float accelPitch = pitch_rad * 180.0 / PI;

  // Leer datos del giroscopio
  float gyroX = g.gyro.x * 180.0 / PI; // Convertir a grados/segundo
  float gyroY = g.gyro.y * 180.0 / PI;
  float gyroZ = g.gyro.z * 180.0 / PI;

  // Calcular delta time
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  if (dt > 0.1) dt = 0.05; // Limitar dt para evitar saltos
  lastTime = currentTime;

  // Integrar datos del giroscopio
  gyroRoll += gyroX * dt;
  gyroPitch += gyroY * dt;
  gyroYaw += gyroZ * dt;

  // Filtro complementario (combina acelerómetro y giroscopio)
  const float tau = 0.98; // Peso del giroscopio
  currentRoll = tau * gyroRoll + (1 - tau) * accelRoll;
  currentPitch = tau * gyroPitch + (1 - tau) * accelPitch;
  currentYaw = gyroYaw;

  // Aplicar filtro pasa-bajos suave a los ángulos
  filtroRoll = alpha * currentRoll + (1 - alpha) * filtroRoll;
  filtroPitch = alpha * currentPitch + (1 - alpha) * filtroPitch;

  // ========================================
  // DATOS PARA EL SERIAL PLOTTER
  // ========================================
  // El Serial Plotter espera números separados por espacios o tabulaciones
  // Cada valor será una línea diferente en la gráfica
  
  // Opción 1: Graficar solo los ángulos principales
  Serial.print(currentRoll);
  Serial.print(" ");
  Serial.print(currentPitch);
  Serial.print(" ");
  Serial.println(currentYaw);
  
  // Opción 2: Graficar con filtros (descomentar para usar esta opción)
  /*
  Serial.print(currentRoll);
  Serial.print(" ");
  Serial.print(currentPitch);
  Serial.print(" ");
  Serial.print(currentYaw);
  Serial.print(" ");
  Serial.print(filtroRoll);
  Serial.print(" ");
  Serial.println(filtroPitch);
  */
  
  // Opción 3: Graficar todo (descomentar para usar esta opción)
  /*
  Serial.print(accelRoll);
  Serial.print(" ");
  Serial.print(accelPitch);
  Serial.print(" ");
  Serial.print(gyroRoll);
  Serial.print(" ");
  Serial.print(gyroPitch);
  Serial.print(" ");
  Serial.print(gyroYaw);
  Serial.print(" ");
  Serial.print(currentRoll);
  Serial.print(" ");
  Serial.print(currentPitch);
  Serial.print(" ");
  Serial.println(currentYaw);
  */

  // Mostrar resultados en el monitor serial (formato legible)
  // Comentar estas líneas si solo quieres ver el plotter
  /*
  Serial.print("Roll: ");
  Serial.print(currentRoll);
  Serial.print("°, Pitch: ");
  Serial.print(currentPitch);
  Serial.print("°, Yaw: ");
  Serial.print(currentYaw);
  Serial.println("°");
  */

  delay(50); // Pequeño retraso para estabilizar las lecturas
}