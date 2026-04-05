// --- PINES MOTORES (L298N) ---
const int ENA = 9;
const int IN1 = 7;
const int IN2 = 6;
const int IN3 = 5;
const int IN4 = 4;
const int ENB = 3;

// --- PINES SENSORES (8 Canales) ---
const int numSensores = 8;
const int sensorPins[numSensores] = {A0, A1, A2, A3, A4, A5, A6, A7};
int lecturas[numSensores];

// --- CONSTANTES PID (Con los últimos ajustes que hicisteis) ---
float Kp = 0.03;   // Volantazo
float Ki = 0.0001;   // Integral (mejor en 0 para que no moleste)
float Kd = 0.45;    // Amortiguador

// --- VARIABLES PID ---
int velocidadBase = 40; 
float errorActual = 0;
float errorAnterior = 0;
float ultimoErrorValido = 0; // 🧠 LA NUEVA MEMORIA
float integral = 0;
float derivativa = 0;
float salidaPID = 0;

int umbral = 900; // ¡Aseguraos de que esto es correcto para vuestra luz!

void setup() {
  Serial.begin(9600);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);

  // Configurar los 8 pines de golpe
  for(int i = 0; i < numSensores; i++) {
    pinMode(sensorPins[i], INPUT);
  }
}

void loop() {
  leerSensores();        
  calcularPosicion();    
  
  if (errorActual == 9999) {
    buscarLinea();       // 🎯 NUEVO: Si se pierde, activa el modo rescate
  } else {
    ejecutarPID();       // Si la ve, hace el PID normal
  }
  
  delay(1); 
}

// 1. Lecturas individuales
void leerSensores() {
  for(int i = 0; i < numSensores; i++) {
    lecturas[i] = analogRead(sensorPins[i]);
  }
}

// 2. Posición ponderada
void calcularPosicion() {
  long promedio = 0;
  int sensoresActivos = 0;
  int pesos[8] = {-3500, -2500, -1500, -500, 500, 1500, 2500, 3500};

  for(int i = 0; i < numSensores; i++) {
    if(lecturas[i] > umbral) {
      promedio += (long)pesos[i];
      sensoresActivos++;
    }
  }

  if(sensoresActivos > 0) {
    errorActual = promedio / sensoresActivos;
    ultimoErrorValido = errorActual; // 🧠 ACTUALIZAMOS LA MEMORIA CONSTANTEMENTE
  } else {
    errorActual = 9999; // Código de pérdida total (todo blanco)
  }
}

// 3. Algoritmo de Control PID
void ejecutarPID() {
  integral = integral + errorActual;
  derivativa = errorActual - errorAnterior;
  
  salidaPID = (Kp * errorActual) + (Ki * integral) + (Kd * derivativa);
  errorAnterior = errorActual;

  // Límite de giro para que no derrape violentamente
  salidaPID = constrain(salidaPID, -80, 80);

  int velMotorA = velocidadBase + salidaPID;
  int velMotorB = velocidadBase - salidaPID;

  motores(velMotorA, velMotorB);
}

// 🎯 4. NUEVA FUNCIÓN: MODO RESCATE
void buscarLinea() {
  int velRotacion = 45; // Velocidad para girar sobre sí mismo
  
  // Si el último error fue positivo (la línea estaba a la derecha)
  if (ultimoErrorValido > 0) {
    // Rueda Izquierda adelante, Rueda Derecha atrás -> Gira a la derecha
    motores(velRotacion, -velRotacion); 
  } 
  // Si el último error fue negativo (la línea estaba a la izquierda)
  else {
    // Rueda Izquierda atrás, Rueda Derecha adelante -> Gira a la izquierda
    motores(-velRotacion, velRotacion);
  }
}

// 🛠️ 5. MOTORES MEJORADOS (¡Ahora permiten marcha atrás!)
void motores(int velA, int velB) {
  // Motor A (Izquierdo)
  if (velA >= 0) {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); // Adelante
  } else {
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); // Atrás
  }
  analogWrite(ENA, abs(velA));

  // Motor B (Derecho)
  if (velB >= 0) {
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); // Adelante
  } else {
    digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); // Atrás
  }
  analogWrite(ENB, abs(velB));
}

void detener() {
  motores(0, 0);
}
