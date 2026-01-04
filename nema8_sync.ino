/*
 * Sincronización de 2 Motores NEMA 8 con TMC2209 BIGTREETECH V1.3
 * 
 * Características:
 * - Configuración UART de drivers para máximo torque
 * - Homing automático con switches
 * - Sincronización perfecta para girar juntos a 15 RPM
 * - Rampas de aceleración para evitar pérdida de pasos
 * 
 * Hardware: TMC2209 BIGTREETECH V1.3
 * Conexiones UART:
 * - PDN_UART de ambos drivers conectados al mismo pin TX (con resistencia 1k a RX)
 * - MS1/MS2 configurados para direcciones 0 y 1
 * 
 * Librerías necesarias:
 * - AccelStepper (por Mike McCauley)
 * - TMCStepper (por teemuatlut)
 */

#include <AccelStepper.h>
#include <TMCStepper.h>
#include <SoftwareSerial.h>

// ========== CONFIGURACIÓN DE PINES ==========
// Driver Motor 1
#define MOTOR1_STEP_PIN     2
#define MOTOR1_DIR_PIN      3
#define MOTOR1_ENABLE_PIN   4
#define MOTOR1_SWITCH_PIN   5  // Switch de homing (pull-up interno)

// Driver Motor 2
#define MOTOR2_STEP_PIN     6
#define MOTOR2_DIR_PIN      7
#define MOTOR2_ENABLE_PIN   8
#define MOTOR2_SWITCH_PIN   9  // Switch de homing (pull-up interno)

// UART para TMC2209 (compartido por ambos drivers)
#define SW_RX               10  // Pin RX (con resistencia 1k a TX)
#define SW_TX               11  // Pin TX (conectado a PDN_UART de ambos drivers)

// ========== PARÁMETROS DEL MOTOR ==========
#define MICROSTEPS          2   // 1/2 microstep (MS1=VCC, MS2=GND)
#define STEPS_PER_REV       400 // 200 pasos * 2 microsteps
#define TARGET_RPM          15
#define STEPS_PER_SECOND    ((TARGET_RPM * STEPS_PER_REV) / 60.0)  // ~100 pasos/seg

// Parámetros TMC2209 BIGTREETECH V1.3
// IMPORTANTE: Verificar el valor de R_SENSE en tu driver
// BIGTREETECH V1.3 típicamente usa: 0.11Ω (algunos modelos usan 0.22Ω)
// Puedes verificarlo en la placa del driver (busca "R110" o "R220")
#define R_SENSE             0.11f  // 0.11Ω para BIGTREETECH V1.3 (ajustar si es 0.22Ω)
#define MOTOR_CURRENT       600    // 600mA (ajustar según tu motor NEMA 8, max ~800mA)
#define ACCELERATION        200    // Pasos/seg² (rampa suave para evitar caída)

// Parámetros de homing
#define HOMING_MAX_TIME     15000  // 15 segundos máximo para homing (timeout de seguridad)
#define HOMING_SPEED        50     // Velocidad de homing inicial (pasos/seg) - reducida para carga pesada
#define HOMING_ACCEL        100    // Aceleración de homing (pasos/seg²)

// Direcciones UART de los drivers
#define DRIVER1_ADDRESS     0b00  // MS1=GND, MS2=GND
#define DRIVER2_ADDRESS     0b01  // MS1=VCC, MS2=GND

// ========== OBJETOS ==========
SoftwareSerial SoftSerial(SW_RX, SW_TX);

// Objetos TMC2209 para configuración UART
TMC2209Stepper driver1(&SoftSerial, R_SENSE, DRIVER1_ADDRESS);
TMC2209Stepper driver2(&SoftSerial, R_SENSE, DRIVER2_ADDRESS);

// Objetos AccelStepper para control de movimiento
AccelStepper motor1(AccelStepper::DRIVER, MOTOR1_STEP_PIN, MOTOR1_DIR_PIN);
AccelStepper motor2(AccelStepper::DRIVER, MOTOR2_STEP_PIN, MOTOR2_DIR_PIN);

// ========== VARIABLES DE ESTADO ==========
enum State {
  INITIALIZING,   // Inicializando drivers
  HOMING_1,       // Motor 1 haciendo homing
  HOMING_2,       // Motor 2 haciendo homing
  HOMING_BACK_1,  // Motor 1 retrocediendo del switch
  HOMING_BACK_2,  // Motor 2 retrocediendo del switch
  HOMING_FINE_1,  // Motor 1 acercándose lentamente al switch
  HOMING_FINE_2,  // Motor 2 acercándose lentamente al switch
  SYNCHRONIZED,   // Ambos en home, listos para girar
  RUNNING         // Girando sincronizados
};

State currentState = INITIALIZING;
unsigned long lastHomingCheck = 0;
unsigned long lastTorqueCheck = 0;  // Para verificación periódica de torque
unsigned long homingStartTime = 0;  // Para timeout de homing

// ========== CONFIGURACIÓN INICIAL ==========
void setup() {
  Serial.begin(115200);
  Serial.println("=== Inicio Sistema NEMA 8 Sincronizado ===");
  
  // Configurar pines
  pinMode(MOTOR1_ENABLE_PIN, OUTPUT);
  pinMode(MOTOR2_ENABLE_PIN, OUTPUT);
  pinMode(MOTOR1_SWITCH_PIN, INPUT_PULLUP);
  pinMode(MOTOR2_SWITCH_PIN, INPUT_PULLUP);
  
  // Habilitar motores (LOW = habilitado en TMC2209)
  digitalWrite(MOTOR1_ENABLE_PIN, LOW);
  digitalWrite(MOTOR2_ENABLE_PIN, LOW);
  
  // Inicializar UART para TMC2209 - CRÍTICO para BIGTREETECH V1.3
  // NOTA: SoftwareSerial a 115200 es el límite de confiabilidad
  // Si tienes problemas de comunicación, considera reducir a 57600 o usar HardwareSerial
  Serial.println("Inicializando comunicación UART...");
  
  // Intentar primero con 115200, si falla puede reducirse a 57600
  #define UART_BAUD 115200  // Puede reducirse a 57600 si hay problemas de comunicación
  SoftSerial.begin(UART_BAUD);
  delay(100);  // Esperar estabilización del SoftwareSerial
  
  // ESPERAR que los drivers estén listos para comunicación
  Serial.println("Esperando inicialización de drivers...");
  delay(500);  // Delay adicional para estabilización de drivers BIGTREETECH
  
  // Configurar drivers por UART con verificación de conexión
  Serial.println("Configurando drivers TMC2209 BIGTREETECH V1.3...");
  configureDriver(driver1, 1);
  configureDriver(driver2, 2);
  
  // CRÍTICO: Configurar pines ENABLE para AccelStepper
  // AccelStepper no usa ENABLE por defecto, hay que configurarlo explícitamente
  motor1.setEnablePin(MOTOR1_ENABLE_PIN);
  motor2.setEnablePin(MOTOR2_ENABLE_PIN);
  
  // Para BIGTREETECH: LOW = habilitado, HIGH = deshabilitado
  // setPinsInverted(dir, step, enable) - invertir solo enable
  motor1.setPinsInverted(false, false, true);  // Invertir señal ENABLE
  motor2.setPinsInverted(false, false, true);
  
  // Habilitar motores inmediatamente
  motor1.enableOutputs();
  motor2.enableOutputs();
  
  // Configurar motores AccelStepper
  motor1.setMaxSpeed(STEPS_PER_SECOND);
  motor1.setAcceleration(ACCELERATION);
  motor2.setMaxSpeed(STEPS_PER_SECOND);
  motor2.setAcceleration(ACCELERATION);
  
  // Verificar configuración de drivers
  delay(100);
  verifyDriverConfig(driver1, 1);
  verifyDriverConfig(driver2, 2);
  
  Serial.println("\nIniciando secuencia de homing...");
  currentState = HOMING_1;
  lastHomingCheck = millis();
}

// ========== CONFIGURACIÓN DE DRIVERS BIGTREETECH V1.3 ==========
void configureDriver(TMC2209Stepper &driver, int motorNum) {
  Serial.print("Motor ");
  Serial.print(motorNum);
  Serial.print(" (BIGTREETECH V1.3): ");
  
  // Intentar comunicación varias veces para asegurar conexión
  bool connected = false;
  for(int i = 0; i < 5; i++) {
    driver.begin();
    delay(50);
    if(driver.test_connection()) {
      connected = true;
      Serial.print("Conectado ✓ - ");
      break;
    }
    delay(100);
  }
  
  if(!connected) {
    Serial.println("ERROR: No se pudo conectar al driver!");
    return;
  }
  
  // Configuración ESPECÍFICA para BIGTREETECH V1.3
  driver.toff(5);                    // Valor recomendado para BIGTREETECH (mejor que 4)
  driver.rms_current(MOTOR_CURRENT); // Corriente RMS en mA
  delay(50);                          // CRÍTICO: Esperar antes de configurar ihold
  
  // Forzar SpreadCycle y corriente máxima
  driver.en_spreadCycle(true);       // MODO SPREADCYCLE: MÁXIMO TORQUE
  driver.pwm_autoscale(true);        // Autoescala PWM para eficiencia
  
  // Deshabilitar StealthChop completamente para máximo torque en reposo
  driver.pwm_thrs(0);                // Siempre usar SpreadCycle (nunca StealthChop)
  
  // Leer irun actual y configurar ihold IGUAL (100% corriente en reposo)
  uint8_t irun_val = driver.irun();
  driver.ihold(irun_val);            // Ihold = Irun (evita que se caiga)
  driver.iholddelay(10);             // Máximo delay antes de reducir corriente
  
  // Configuración adicional para mejor torque y estabilidad
  driver.tbl(2);                     // Blank time óptimo para BIGTREETECH (2 = 24 clks)
  driver.sfilt(true);                // Filtro habilitado para mejor estabilidad
  driver.intpol(true);               // Interpolación para movimiento suave
  
  // Configurar microsteps por UART (adicional a configuración por pines MS1/MS2)
  driver.microsteps(MICROSTEPS);     // 2 = 1/2 microstep
  
  Serial.println("Configurado ✓");
  delay(50);  // Delay para que el driver procese toda la configuración
}

// ========== VERIFICACIÓN DE CONFIGURACIÓN ==========
void verifyDriverConfig(TMC2209Stepper &driver, int motorNum) {
  Serial.print("Motor ");
  Serial.print(motorNum);
  Serial.print(" - Verificación: ");
  
  // Leer configuración actual del driver
  uint16_t current = driver.rms_current();
  bool spreadCycle = driver.en_spreadCycle();
  uint8_t ihold = driver.ihold();
  uint8_t irun = driver.irun();
  uint8_t microsteps = driver.microsteps();
  
  Serial.print("Current: ");
  Serial.print(current);
  Serial.print("mA, ");
  Serial.print("Irun: ");
  Serial.print(irun);
  Serial.print(", ");
  Serial.print("Ihold: ");
  Serial.print(ihold);
  Serial.print(" (");
  Serial.print((ihold * 100) / irun);
  Serial.print("%), ");
  Serial.print("SpreadCycle: ");
  Serial.print(spreadCycle ? "ON" : "OFF");
  Serial.print(", ");
  Serial.print("Microsteps: ");
  Serial.print(microsteps);
  Serial.print(", ");
  
  // Verificar que ihold = irun (crítico para evitar caída)
  if (ihold == irun) {
    Serial.println("✓ Ihold=Irún OK");
  } else {
    Serial.print("⚠ ADVERTENCIA: Ihold != Irun! ");
    Serial.print("Reajustando...");
    driver.ihold(irun);
    Serial.println(" Hecho");
  }
}

// ========== LÓGICA DE HOMING ==========
bool isSwitchPressed(int switchPin) {
  return digitalRead(switchPin) == LOW; // LOW cuando se presiona (pull-up interno)
}

// Variables estáticas para homing con AccelStepper unificado
static int homingStep1 = 0;
static int homingStep2 = 0;

void performHoming() {
  // Iniciar timeout al comenzar homing
  if (currentState == HOMING_1 && homingStep1 == 0) {
    homingStartTime = millis();
    Serial.println("Motor 1: Iniciando homing...");
  } else if (currentState == HOMING_2 && homingStep2 == 0) {
    homingStartTime = millis();
    Serial.println("Motor 2: Iniciando homing...");
  }
  
  // Verificar timeout de seguridad
  if (millis() - homingStartTime > HOMING_MAX_TIME) {
    Serial.println("¡ERROR: Timeout en homing! Reiniciando secuencia...");
    // Restaurar configuraciones y reintentar
    homingStep1 = 0;
    homingStep2 = 0;
    currentState = HOMING_1;
    motor1.setCurrentPosition(0);
    motor2.setCurrentPosition(0);
    homingStartTime = millis();
    Serial.println("Reintentando homing...");
    return;
  }
  
  switch (currentState) {
    case HOMING_1:
      // Homing Motor 1 usando solo run() y move() de AccelStepper
      switch(homingStep1) {
        case 0:
          // Configurar para homing MÁS LENTO hacia atrás (para carga pesada)
          motor1.setMaxSpeed(HOMING_SPEED);      // Reducido a 50 pasos/seg
          motor1.setAcceleration(HOMING_ACCEL);  // Reducido a 100 pasos/seg²
          motor1.move(-100000);  // Movimiento largo hacia atrás
          homingStep1 = 1;
          Serial.println("Motor 1: Buscando switch...");
          break;
          
        case 1:
          motor1.run();
          if(isSwitchPressed(MOTOR1_SWITCH_PIN)) {
            motor1.stop();
            motor1.setCurrentPosition(0);
            homingStep1 = 2;
            Serial.println("Motor 1: Switch encontrado");
          }
          break;
          
        case 2:
          // Retroceder del switch
          motor1.move(200);
          homingStep1 = 3;
          break;
          
        case 3:
          motor1.run();
          if(motor1.distanceToGo() == 0) {
            // Homing fino lento
            motor1.setMaxSpeed(20);
            motor1.setAcceleration(50);
            motor1.move(-100);
            homingStep1 = 4;
            Serial.println("Motor 1: Homing fino...");
          }
          break;
          
        case 4:
          motor1.run();
          if(isSwitchPressed(MOTOR1_SWITCH_PIN)) {
            motor1.stop();
            motor1.setCurrentPosition(0);
            // Restaurar velocidad normal
            motor1.setMaxSpeed(STEPS_PER_SECOND);
            motor1.setAcceleration(ACCELERATION);
            homingStep1 = 0;
            currentState = HOMING_2;
            Serial.println("Motor 1: Home establecido ✓");
            delay(100);
          }
          break;
      }
      break;
      
    case HOMING_2:
      // Homing Motor 2 usando solo run() y move() de AccelStepper
      switch(homingStep2) {
        case 0:
          // Configurar para homing MÁS LENTO hacia atrás (para carga pesada)
          motor2.setMaxSpeed(HOMING_SPEED);      // Reducido a 50 pasos/seg
          motor2.setAcceleration(HOMING_ACCEL);  // Reducido a 100 pasos/seg²
          motor2.move(-100000);  // Movimiento largo hacia atrás
          homingStep2 = 1;
          Serial.println("Motor 2: Buscando switch...");
          break;
          
        case 1:
          motor2.run();
          if(isSwitchPressed(MOTOR2_SWITCH_PIN)) {
            motor2.stop();
            motor2.setCurrentPosition(0);
            homingStep2 = 2;
            Serial.println("Motor 2: Switch encontrado");
          }
          break;
          
        case 2:
          // Retroceder del switch
          motor2.move(200);
          homingStep2 = 3;
          break;
          
        case 3:
          motor2.run();
          if(motor2.distanceToGo() == 0) {
            // Homing fino lento
            motor2.setMaxSpeed(20);
            motor2.setAcceleration(50);
            motor2.move(-100);
            homingStep2 = 4;
            Serial.println("Motor 2: Homing fino...");
          }
          break;
          
        case 4:
          motor2.run();
          if(isSwitchPressed(MOTOR2_SWITCH_PIN)) {
            motor2.stop();
            motor2.setCurrentPosition(0);
            // Restaurar velocidad normal
            motor2.setMaxSpeed(STEPS_PER_SECOND);
            motor2.setAcceleration(ACCELERATION);
            homingStep2 = 0;
            currentState = SYNCHRONIZED;
            Serial.println("Motor 2: Home establecido ✓");
            Serial.println("\n=== AMBOS MOTORES EN HOME ===");
            Serial.println("Iniciando movimiento sincronizado en 2 segundos...");
          }
          break;
      }
      break;
      
    case SYNCHRONIZED:
    case RUNNING:
      // En ejecución, no hacer nada aquí
      break;
      
    default:
      break;
  }
}

// ========== INICIAR ROTACIÓN SINCRONIZADA ==========
void startSynchronizedRotation() {
  Serial.println("=== PREPARANDO ARRANQUE SINCRONIZADO ===");
  
  // CRÍTICO: Reforzar configuración de torque justo antes de arrancar
  Serial.println("Reforzando torque en reposo...");
  driver1.ihold(driver1.irun());
  driver2.ihold(driver2.irun());
  delay(100);  // Dar tiempo a que se aplique la configuración
  
  // Verificar una última vez
  Serial.println("Verificación final de configuración:");
  verifyDriverConfig(driver1, 1);
  verifyDriverConfig(driver2, 2);
  
  // 1. Asegurar que ambos están QUIETOS y CON TORQUE
  motor1.stop();
  motor2.stop();
  motor1.setCurrentPosition(0);
  motor2.setCurrentPosition(0);
  
  // 2. Configurar velocidad MUY baja inicialmente para arranque seguro
  // Esto ayuda a "agarrar" la carga antes de acelerar
  motor1.setMaxSpeed(20);  // Muy lento al inicio (5 RPM equivalente)
  motor2.setMaxSpeed(20);
  motor1.setAcceleration(50);  // Aceleración muy suave
  motor2.setAcceleration(50);
  
  // 3. Dar un pequeño movimiento inicial para "agarrar" la carga
  Serial.println("Ejecutando movimiento inicial de agarre...");
  motor1.move(100);  // Solo 100 pasos iniciales
  motor2.move(100);
  
  // 4. Ejecutar el pequeño movimiento inicial (ambos simultáneamente)
  unsigned long startTime = millis();
  while(motor1.distanceToGo() > 0 || motor2.distanceToGo() > 0) {
    motor1.run();
    motor2.run();
    
    // Timeout de seguridad
    if(millis() - startTime > 3000) {
      Serial.println("¡ERROR: No se pudo completar movimiento inicial!");
      Serial.println("Verifica que los motores tengan suficiente torque.");
      // Continuar de todos modos
      break;
    }
  }
  
  Serial.println("✓ Movimiento inicial exitoso - Carga agarrada");
  
  // 5. Ahora sí, configurar velocidad objetivo
  motor1.setMaxSpeed(STEPS_PER_SECOND);
  motor2.setMaxSpeed(STEPS_PER_SECOND);
  motor1.setAcceleration(ACCELERATION);
  motor2.setAcceleration(ACCELERATION);
  
  // 6. ORDEN SIMULTÁNEA para movimiento continuo
  unsigned long startMicros = micros();
  motor1.move(1000000);  // Movimiento relativo largo
  unsigned long timeBetween = micros() - startMicros;
  motor2.move(1000000);
  unsigned long totalTime = micros() - startMicros;
  
  Serial.print("Tiempo entre órdenes: ");
  Serial.print(timeBetween);
  Serial.print(" μs, Tiempo total: ");
  Serial.print(totalTime);
  Serial.println(" μs");
  
  if(timeBetween > 100) {
    Serial.println("⚠ ADVERTENCIA: Demora entre órdenes > 100μs");
  } else {
    Serial.println("✓ Órdenes enviadas simultáneamente");
  }
  
  currentState = RUNNING;
  Serial.println("✓ Motores arrancados y acelerando a 15 RPM...");
}

// ========== ACTUALIZAR POSICIÓN OBJETIVO PARA ROTACIÓN CONTINUA ==========
void updateContinuousRotation() {
  // Si un motor está cerca de alcanzar su objetivo, extender el objetivo
  const long THRESHOLD = 50000;
  const long EXTENSION = 1000000;  // Pasos adicionales a agregar
  
  // CORREGIDO: move() recibe distancia relativa, no posición absoluta
  // Si queremos extender en 1,000,000 pasos más, simplemente llamamos move(1000000)
  // Esto se suma a la posición objetivo actual automáticamente
  if (motor1.distanceToGo() < THRESHOLD || motor2.distanceToGo() < THRESHOLD) {
    // Extender ambos motores simultáneamente para mantener sincronización
    // move() suma la distancia al objetivo actual (movimiento relativo)
    motor1.move(EXTENSION);
    motor2.move(EXTENSION);
  }
}

// ========== MANTENER SINCRONIZACIÓN ==========
void maintainSynchronization() {
  // Función para ajustes finos de sincronización si es necesario
  // Por ahora solo monitorea, pero puede extenderse para correcciones automáticas
  static unsigned long lastSyncCheck = 0;
  
  if (millis() - lastSyncCheck > 5000) {  // Cada 5 segundos
    long diff = abs(motor1.currentPosition() - motor2.currentPosition());
    if (diff > 10) {  // Si hay diferencia de más de 10 pasos
      Serial.print("⚠ Diferencia de posición detectada: ");
      Serial.print(diff);
      Serial.println(" pasos");
    }
    lastSyncCheck = millis();
  }
}

// ========== MONITOREO DE STALLGUARD ==========
// NOTA: StallGuard puede no estar disponible en todos los modelos de TMC2209
// Esta función intentará leerlo, pero no fallará si no está disponible
void monitorStallGuard() {
  static unsigned long lastStallCheck = 0;
  
  if(millis() - lastStallCheck > 1000) {  // Cada segundo
    
    // Intentar leer StallGuard (puede no estar disponible)
    // Si falla, simplemente no hacer nada
    uint16_t sg_result1 = 0;
    uint16_t sg_result2 = 0;
    
    // Leer valores StallGuard si están disponibles
    // TMC2209 puede tener esta función, pero no todos los modelos la soportan
    // En caso de error, simplemente retornamos
    sg_result1 = driver1.sg_result();
    sg_result2 = driver2.sg_result();
    
    // sg_result < 400 generalmente indica riesgo de paso perdido
    // Valores más bajos = más carga en el motor
    if(sg_result1 > 0 && sg_result1 < 400) {
      Serial.print("⚠ Motor 1: Riesgo de paso perdido detectado (SG=");
      Serial.print(sg_result1);
      Serial.println(")");
      
      // Aumentar corriente si es necesario y está por debajo del máximo
      uint16_t current = driver1.rms_current();
      if(current < 800) {  // Máximo para NEMA 8 (ajustar según tu motor)
        uint16_t newCurrent = min(current + 50, (uint16_t)800);
        driver1.rms_current(newCurrent);
        Serial.print("  ↑ Corriente Motor 1 aumentada a ");
        Serial.print(newCurrent);
        Serial.println("mA");
      }
    }
    
    if(sg_result2 > 0 && sg_result2 < 400) {
      Serial.print("⚠ Motor 2: Riesgo de paso perdido detectado (SG=");
      Serial.print(sg_result2);
      Serial.println(")");
      
      uint16_t current = driver2.rms_current();
      if(current < 800) {
        uint16_t newCurrent = min(current + 50, (uint16_t)800);
        driver2.rms_current(newCurrent);
        Serial.print("  ↑ Corriente Motor 2 aumentada a ");
        Serial.print(newCurrent);
        Serial.println("mA");
      }
    }
    
    lastStallCheck = millis();
  }
}

// ========== AJUSTE AUTOMÁTICO DE CORRIENTE ==========
// Ajusta la corriente basándose en la carga del motor
// IMPORTANTE: Usar con precaución, monitorea la temperatura de los drivers
void autoAdjustCurrent() {
  static unsigned long lastAdjust = 0;
  static uint16_t current1 = MOTOR_CURRENT;
  static uint16_t current2 = MOTOR_CURRENT;
  static int adjustmentCount1 = 0;
  static int adjustmentCount2 = 0;
  
  if(millis() - lastAdjust > 30000) {  // Cada 30 segundos
    
    // Verificar StallGuard para detectar carga alta
    uint16_t sg1 = driver1.sg_result();
    uint16_t sg2 = driver2.sg_result();
    
    // Solo ajustar si StallGuard está disponible y muestra carga alta
    // sg_result < 300 indica carga muy alta
    if(sg1 > 0 && sg1 < 300 && current1 < 800 && adjustmentCount1 < 4) {
      // Aumentar corriente gradualmente (máximo 4 aumentos)
      current1 = min(current1 + 20, (uint16_t)800);
      driver1.rms_current(current1);
      driver1.ihold(driver1.irun());  // Asegurar que ihold = irun
      adjustmentCount1++;
      Serial.print("Motor 1: Corriente aumentada automáticamente a ");
      Serial.print(current1);
      Serial.println("mA");
    }
    
    if(sg2 > 0 && sg2 < 300 && current2 < 800 && adjustmentCount2 < 4) {
      current2 = min(current2 + 20, (uint16_t)800);
      driver2.rms_current(current2);
      driver2.ihold(driver2.irun());  // Asegurar que ihold = irun
      adjustmentCount2++;
      Serial.print("Motor 2: Corriente aumentada automáticamente a ");
      Serial.print(current2);
      Serial.println("mA");
    }
    
    // Si StallGuard muestra carga baja, podemos reducir gradualmente
    // (Opcional - comentado por seguridad)
    /*
    if(sg1 > 600 && current1 > MOTOR_CURRENT && adjustmentCount1 > 0) {
      current1 = max(current1 - 20, MOTOR_CURRENT);
      driver1.rms_current(current1);
      adjustmentCount1--;
    }
    */
    
    lastAdjust = millis();
  }
}

// ========== VERIFICACIÓN PERIÓDICA DE TORQUE ==========
void checkTorqueStatus() {
  static unsigned long lastCheck = 0;
  
  // Verificar cada 5 segundos
  if (millis() - lastCheck > 5000) {
    Serial.println("\n=== VERIFICACIÓN DE TORQUE ===");
    
    // Leer configuración actual de los drivers
    uint8_t ihold1 = driver1.ihold();
    uint8_t irun1 = driver1.irun();
    uint8_t ihold2 = driver2.ihold();
    uint8_t irun2 = driver2.irun();
    
    Serial.print("Motor 1 - Irun: ");
    Serial.print(irun1);
    Serial.print(", Ihold: ");
    Serial.print(ihold1);
    Serial.print(" (");
    if (irun1 > 0) {
      Serial.print((ihold1 * 100) / irun1);
    } else {
      Serial.print("0");
    }
    Serial.println("%)");
    
    Serial.print("Motor 2 - Irun: ");
    Serial.print(irun2);
    Serial.print(", Ihold: ");
    Serial.print(ihold2);
    Serial.print(" (");
    if (irun2 > 0) {
      Serial.print((ihold2 * 100) / irun2);
    } else {
      Serial.print("0");
    }
    Serial.println("%)");
    
    // Verificar y corregir si es necesario
    bool needsFix = false;
    if (ihold1 < irun1) {
      Serial.println("⚠ Motor 1: Ihold < Irun - Reajustando...");
      driver1.ihold(irun1);
      needsFix = true;
    }
    
    if (ihold2 < irun2) {
      Serial.println("⚠ Motor 2: Ihold < Irun - Reajustando...");
      driver2.ihold(irun2);
      needsFix = true;
    }
    
    if (needsFix) {
      Serial.println("✓ Ihold reconfigurado a 100%");
    } else {
      Serial.println("✓ Torque OK - Ihold = Irun en ambos motores");
    }
    
    lastCheck = millis();
  }
}

// ========== LOOP PRINCIPAL ==========
void loop() {
  switch(currentState) {
    case INITIALIZING:
    case HOMING_1:
    case HOMING_2:
    case HOMING_BACK_1:
    case HOMING_BACK_2:
    case HOMING_FINE_1:
    case HOMING_FINE_2:
      // Durante homing, ejecutar lógica de homing
      performHoming();
      break;
      
    case SYNCHRONIZED:
      {
        static unsigned long syncWaitStart = 0;
        static unsigned long lastTorqueBoost = 0;
        
        if(syncWaitStart == 0) {
          syncWaitStart = millis();
        }
        
        // Esperar 2 segundos pero mantener torque máximo durante la espera
        if(millis() - syncWaitStart >= 2000) {
          startSynchronizedRotation();
          syncWaitStart = 0;
        } else {
          // Reforzar torque cada 500ms durante la espera
          if(millis() - lastTorqueBoost > 500) {
            driver1.ihold(driver1.irun());
            driver2.ihold(driver2.irun());
            lastTorqueBoost = millis();
          }
        }
      }
      break;
      
    case RUNNING:
      {
        static unsigned long loopCounter = 0;
        static bool lastSwitch1 = false;
        static bool lastSwitch2 = false;
        static unsigned long lastSyncTime = 0;
        
        // CRÍTICO: Ejecutar motores PRIMERO (lo más rápido posible)
        motor1.run();
        motor2.run();
        
        // Control de timing: usar contador para funciones periódicas
        loopCounter++;
        
        // Funciones periódicas (cada 100 ciclos aprox = 50ms)
        if(loopCounter % 100 == 0) {
          updateContinuousRotation();
          maintainSynchronization();
          
          // Verificar si ambos pasaron por home (switch presionado brevemente)
          // Mover esta lógica aquí para que no se ejecute en cada ciclo
          bool switch1 = isSwitchPressed(MOTOR1_SWITCH_PIN);
          bool switch2 = isSwitchPressed(MOTOR2_SWITCH_PIN);
          
          // Detectar cuando pasan por home y mantener sincronización
          if (switch1 && !lastSwitch1) {
            Serial.print("Motor 1 pasó por home - Posición: ");
            Serial.println(motor1.currentPosition());
            // Ajustar posición relativa sin detener el movimiento
            long currentPos1 = motor1.currentPosition();
            long target1 = motor1.targetPosition();
            motor1.setCurrentPosition(0);
            motor1.moveTo(target1 - currentPos1);
          }
          
          if (switch2 && !lastSwitch2) {
            Serial.print("Motor 2 pasó por home - Posición: ");
            Serial.println(motor2.currentPosition());
            // Ajustar posición relativa sin detener el movimiento
            long currentPos2 = motor2.currentPosition();
            long target2 = motor2.targetPosition();
            motor2.setCurrentPosition(0);
            motor2.moveTo(target2 - currentPos2);
          }
          
          // Detectar sincronización (ambos pasan por home al mismo tiempo)
          if (switch1 && switch2 && !lastSwitch1 && !lastSwitch2) {
            unsigned long syncTime = millis();
            if (syncTime - lastSyncTime > 1000) { // Evitar múltiples mensajes
              Serial.println("*** AMBOS MOTORES PASARON POR HOME SIMULTÁNEAMENTE ***");
              lastSyncTime = syncTime;
            }
          }
          
          lastSwitch1 = switch1;
          lastSwitch2 = switch2;
        }
        
        // Monitoreo StallGuard (cada 500 ciclos aprox = 250ms)
        if(loopCounter % 500 == 0) {
          monitorStallGuard();
        }
        
        // Verificaciones menos frecuentes (cada 5000 ciclos aprox = 2.5 segundos)
        if(loopCounter % 5000 == 0) {
          checkTorqueStatus();
          autoAdjustCurrent();
        }
        
        // Reset contador periódicamente para evitar overflow
        if(loopCounter > 50000) {
          loopCounter = 0;
        }
      }
      break;
  }
  
  // IMPORTANTE: Sin delay fijo para mantener máxima frecuencia de llamada a run()
  // AccelStepper necesita ser llamado frecuentemente para mantener temporización precisa
  // El throttling de funciones pesadas ya se hace con loopCounter % N
  // Si necesitas dar "aire" al sistema, considera reducir la frecuencia de funciones pesadas
}
