# Sistema de Sincronización de Motores NEMA 8 con TMC2209 BIGTREETECH V1.3

Sistema para sincronizar 2 motores NEMA 8 usando drivers **TMC2209 BIGTREETECH V1.3** con configuración UART para máximo torque y sincronización coordinada.

## Características

- ✅ Configuración UART de drivers TMC2209 para máximo torque (modo SpreadCycle)
- ✅ Corriente de reposo igual a corriente de movimiento (evita caída del motor)
- ✅ Homing automático con switches para ambos motores
- ✅ Sincronización coordinada para girar juntos a 15 RPM (ver limitaciones)
- ✅ Rampas de aceleración suaves para evitar pérdida de pasos
- ✅ Microstep 1/2 (MS1=VCC, MS2=GND) para mayor torque

## Requisitos de Hardware

### Motores y Drivers
- 2x Motor NEMA 8 paso a paso (1.8° por paso)
- 2x Driver **TMC2209 BIGTREETECH V1.3** (versión específica)
- Fuente de alimentación: **24V mínimo 4A** (recomendado para mejor torque)
- Condensador electrolítico: 100µF mínimo en cada driver (absorbe picos de corriente)

**Nota sobre BIGTREETECH V1.3:**
- Este código está optimizado específicamente para la versión V1.3 de BIGTREETECH
- El valor de R_SENSE puede variar: típicamente 0.11Ω, algunos modelos usan 0.22Ω
- Verifica el valor en la placa del driver (busca etiquetas como "R110" o "R220")

### Switches
- 2x Switches mecánicos (NO - Normalmente Abierto) o sensores de fin de carrera
- Resistencia pull-up interna del Arduino (no requiere resistencia externa)

### Conexiones UART
- Resistencia de **1kΩ** entre el pin TX del Arduino y el pin RX
- Todos los pines PDN_UART de los drivers conectados al mismo punto

**IMPORTANTE - Limitaciones de SoftwareSerial:**
- SoftwareSerial a 115200 baud es el límite de confiabilidad en muchos Arduinos
- Si experimentas problemas de comunicación UART, considera:
  - Reducir la velocidad a 57600 baud (cambiar `#define UART_BAUD` en el código)
  - Usar HardwareSerial si tu Arduino tiene puertos UART adicionales disponibles
  - Verificar conexiones y resistencias

## Instalación de Librerías

Instala las siguientes librerías desde el Gestor de Librerías de Arduino IDE:

1. **AccelStepper** (por Mike McCauley)
   - Sketch → Incluir Librería → Administrar Librerías → Buscar "AccelStepper"
   - Versión recomendada: 1.64 o superior

2. **TMCStepper** (por teemuatlut)
   - Sketch → Incluir Librería → Administrar Librerías → Buscar "TMCStepper"
   - Versión recomendada: 0.7.2 o superior

## Conexiones

### Motor 1 (Dirección UART: 0)
```
TMC2209 Motor 1:
  - STEP     → Pin 2 Arduino
  - DIR      → Pin 3 Arduino
  - EN       → Pin 4 Arduino
  - PDN_UART → Pin 11 Arduino (compartido con Motor 2)
  - MS1      → GND (dirección UART 0)
  - MS2      → GND (dirección UART 0)
  - VCC      → 5V
  - GND      → GND común
  - VM       → 24V (fuente principal)
  - M1A, M1B → Bobina 1 del motor NEMA 8
  - M2A, M2B → Bobina 2 del motor NEMA 8

Switch Motor 1:
  - Terminal 1 → Pin 5 Arduino
  - Terminal 2 → GND
```

### Motor 2 (Dirección UART: 1)
```
TMC2209 Motor 2:
  - STEP     → Pin 6 Arduino
  - DIR      → Pin 7 Arduino
  - EN       → Pin 8 Arduino
  - PDN_UART → Pin 11 Arduino (compartido con Motor 1)
  - MS1      → 5V (dirección UART 1)
  - MS2      → GND (dirección UART 1)
  - VCC      → 5V
  - GND      → GND común
  - VM       → 24V (fuente principal)
  - M1A, M1B → Bobina 1 del motor NEMA 8
  - M2A, M2B → Bobina 2 del motor NEMA 8

Switch Motor 2:
  - Terminal 1 → Pin 9 Arduino
  - Terminal 2 → GND
```

### Conexión UART Compartida (CRÍTICA)
```
Arduino:
  Pin 11 (TX) ──[1kΩ]── Pin 10 (RX)
                  │
                  └─── PDN_UART Motor 1
                  └─── PDN_UART Motor 2
```

**Importante:** La resistencia de 1kΩ entre TX y RX es necesaria para que el Arduino pueda recibir respuestas de los drivers.

## Configuración de Direcciones UART

Cada driver TMC2209 necesita una dirección única para comunicación UART:

| Driver | MS1 | MS2 | Dirección UART |
|--------|-----|-----|----------------|
| Motor 1 | GND | GND | 0 (0b00) |
| Motor 2 | VCC | GND | 1 (0b01) |

Para 4 motores en el futuro:
| Driver | MS1 | MS2 | Dirección UART |
|--------|-----|-----|----------------|
| Motor 1 | GND | GND | 0 (0b00) |
| Motor 2 | VCC | GND | 1 (0b01) |
| Motor 3 | GND | VCC | 2 (0b10) |
| Motor 4 | VCC | VCC | 3 (0b11) |

## Ajuste de Corriente (VREF) - BIGTREETECH V1.3

Aunque el código configura la corriente por UART, también puedes ajustar el potenciómetro VREF del driver:

1. Conecta un multímetro entre GND y el pin VREF del driver
2. Ajusta el potenciómetro hasta obtener: **VREF = Corriente deseada × R_SENSE × 1.414**
3. Para 600mA con R_SENSE=0.11Ω: VREF ≈ 0.093V
4. Para 600mA con R_SENSE=0.22Ω: VREF ≈ 0.186V

**Nota sobre BIGTREETECH V1.3:**
- La configuración por UART tiene prioridad sobre el potenciómetro VREF
- El VREF debe estar aproximadamente ajustado (no necesita ser exacto)
- Si no estás seguro del R_SENSE, prueba con 0.11Ω primero (el más común en BIGTREETECH)
- Si la corriente parece incorrecta, verifica el valor R_SENSE en la placa y ajústalo en el código

## Parámetros Ajustables en el Código

```cpp
#define MOTOR_CURRENT       600    // Corriente en mA (ajustar según tu motor NEMA 8, max ~800mA)
#define TARGET_RPM          15     // Velocidad objetivo en RPM
#define ACCELERATION        200    // Aceleración en pasos/seg² (ajustar si es muy rápido/lento)
#define R_SENSE             0.11f  // BIGTREETECH V1.3: típicamente 0.11Ω (algunos usan 0.22Ω)
```

**IMPORTANTE - Verificar R_SENSE en BIGTREETECH V1.3:**
- Busca en la placa del driver una resistencia marcada como "R110" (0.11Ω) o "R220" (0.22Ω)
- O revisa la documentación de tu modelo específico
- Si el motor no tiene suficiente torque o se calienta demasiado, ajusta R_SENSE en el código

## Funcionamiento

### Secuencia de Inicio

1. **Inicialización**: Configura los drivers TMC2209 por UART
   - Activa modo SpreadCycle (máximo torque)
   - Configura corriente de reposo igual a corriente de movimiento
   - Verifica configuración

2. **Homing Motor 1**:
   - Retrocede hasta encontrar el switch
   - Retrocede 200 pasos
   - Se acerca lentamente hasta tocar el switch
   - Establece posición 0

3. **Homing Motor 2**:
   - Mismo proceso que Motor 1

4. **Sincronización**:
   - Ambos motores esperan 2 segundos
   - Inician movimiento simultáneo con rampa de aceleración
   - Giran a 15 RPM sincronizados

### Ventajas de Esta Solución

1. **No se cae el motor**: 
   - Corriente de reposo igual a corriente de movimiento (`ihold = irun`)
   - Rampas de aceleración suaves evitan cambios bruscos
   - Movimiento inicial pequeño para "agarrar" la carga antes de acelerar

2. **Sincronización coordinada**:
   - Ambos motores reciben órdenes en el mismo ciclo del `loop()`
   - AccelStepper maneja la temporización de cada motor
   - **Limitación importante**: AccelStepper calcula tiempos internamente y los pulsos STEP no son verdaderamente simultáneos a nivel hardware
   - La diferencia típica es muy pequeña (<1ms), pero puede causar drift gradual con carga pesada
   - Para sincronización perfecta a nivel de pulso, se requiere hardware dedicado o generador único de pasos

3. **Máximo torque**:
   - Modo SpreadCycle activado
   - Voltaje 24V para mejor respuesta de corriente
   - Monitoreo de carga (StallGuard) y ajuste automático de corriente

### Limitaciones Conocidas

1. **Sincronización**: La sincronización es coordinada pero no perfecta a nivel de pulso. Para aplicaciones críticas donde se requiere sincronización perfecta a nivel hardware, considera:
   - Un único generador de pasos (timer ISR) que alimente ambos STEP simultáneamente
   - Controlador de movimiento multieje dedicado
   - Hardware de motion control especializado

2. **SoftwareSerial**: A 115200 baud puede ser frágil. Si experimentas problemas de comunicación, reduce a 57600 o usa HardwareSerial.

3. **StallGuard**: La detección de pasos perdidos es orientativa y puede ser ruidosa a bajas velocidades. No es equivalente a control cerrado (closed-loop).

## Troubleshooting

### El motor se cae al iniciar
- Verifica que `ihold = irun` está configurado (verificar en Serial Monitor)
- Aumenta `ACCELERATION` a un valor menor (ej: 100) para rampa más suave
- Verifica que el voltaje es 24V
- Ajusta `MOTOR_CURRENT` si es necesario

### Los motores no están sincronizados / Drift gradual
- Verifica que ambos usan la misma configuración de velocidad y aceleración
- Para aplicaciones críticas, considera que AccelStepper no garantiza sincronización perfecta a nivel de pulso
- Si el drift es significativo, puede ser necesario:
  - Reducir la carga mecánica
  - Verificar que no hay fricción desigual entre motores
  - Considerar hardware dedicado para sincronización perfecta

### Problemas de comunicación UART (BIGTREETECH V1.3)
- Verifica la resistencia de 1kΩ entre TX y RX
- Confirma que las direcciones MS1/MS2 están correctas
- Revisa en Serial Monitor los mensajes de configuración
- **Para BIGTREETECH V1.3:** Verifica que el pin PDN_UART esté conectado correctamente
- Si no hay respuesta del driver, verifica que el VCC del driver esté a 5V

### Verificar valor de R_SENSE en BIGTREETECH V1.3
1. **Método 1 - Revisar la placa:**
   - Busca una resistencia pequeña cerca del chip TMC2209
   - Si está marcada "R110" = 0.11Ω
   - Si está marcada "R220" = 0.22Ω

2. **Método 2 - Prueba experimental:**
   - Si la corriente configurada parece demasiado baja (motor débil), prueba con R_SENSE = 0.22Ω
   - Si la corriente parece demasiado alta (driver se calienta), prueba con R_SENSE = 0.11Ω
   - Ajusta el valor en el código y vuelve a cargar

3. **Método 3 - Verificar en Serial Monitor:**
   - El código muestra la corriente configurada al inicio
   - Si el valor no coincide con lo esperado, puede ser problema de R_SENSE

### El homing no funciona
- Verifica que los switches están conectados correctamente (pull-up interno)
- Ajusta las velocidades de homing si es necesario (valores `setSpeed()` en la función `performHoming()`)

## Escalado a 4 Motores

Para usar 4 motores, simplemente:
1. Agrega las conexiones de los motores 3 y 4
2. Configura MS1/MS2 para direcciones 2 y 3
3. Crea objetos `driver3`, `driver4`, `motor3`, `motor4`
4. Aumenta la capacidad de la fuente a 8A mínimo

## Licencia

Código de ejemplo para uso educativo y personal.

