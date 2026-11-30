#include <Adafruit_NeoPixel.h>

// ---- Direccionales ----
const int PIN_IZQ = 18;
const int PIN_DER = 19;
const int POR_LADO = 14;
const int BRILLO = 15;                  
const unsigned long INTERVALO = 30;     
const int PASOS = 28;

// ---- Buzzer ----
const int PIN_BUZZER = 25;              
const bool SUENA_CON_HIGH = true;       

// ---- Radar ----
const int RADAR_RX = 16;   
const int RADAR_TX = 17;   

// ---- Ajustes ----
const int MIN_DIST = 750;   
const int MAX_LADO = 800;      
const int INICIO_ALERTA = 3000; 
const int ACERCAMIENTO = 200;  

const int MUESTRAS = 5;       

uint8_t trama[30];
int n = 0;
int posX[3], posY[3];
int histX[3][MUESTRAS], histY[3][MUESTRAS];
int cuantas[3] = {0, 0, 0};
unsigned long ultimaTrama = 0;
unsigned long ultimaMuestra = 0;
int nivelAlerta = 0;                  

Adafruit_NeoPixel tiraIzq(POR_LADO, PIN_IZQ, NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel tiraDer(POR_LADO, PIN_DER, NEO_GRB + NEO_KHZ800);

struct Boton {
  int pin;
  bool reposo, lectura, estable;
  unsigned long cambio;

  void iniciar() {
    pinMode(pin, INPUT);
    reposo = lectura = estable = digitalRead(pin);
    cambio = 0;
  }

  bool presionado() {
    bool r = digitalRead(pin);
    if (r != lectura) {
      lectura = r;
      cambio = millis();
    }
    if (millis() - cambio >= 30 && r != estable) {
      estable = r;
      return estable != reposo;
    }
    return false;
  }
};

Boton izq = {26};
Boton der = {27};

int modo = 0;  
int paso = 0;
unsigned long ultimoPaso = 0;

void apagar() {
  tiraIzq.clear();
  tiraDer.clear();
  tiraIzq.show();
  tiraDer.show();
}

void cambiarModo(int nuevo) {
  modo = (modo == nuevo) ? 0 : nuevo;
  paso = 0;
  apagar();
}

void animar() {
  tiraIzq.clear();
  tiraDer.clear();
  int encendidos = (paso < 18) ? min(paso + 1, POR_LADO) : 0;

  for (int i = 0; i < encendidos; i++) {
    if (modo == 1) {
      tiraIzq.setPixelColor(i, tiraIzq.Color(255, 100, 0));
    } else {
      tiraDer.setPixelColor(i, tiraDer.Color(255, 100, 0));
    }
  }

  tiraIzq.show();
  tiraDer.show();
  paso = (paso + 1) % PASOS;
}

void sonar(bool encendido) {
  digitalWrite(PIN_BUZZER, (encendido == SUENA_CON_HIGH) ? HIGH : LOW);
}


void actualizarBuzzer() {
  if (nivelAlerta == 3) {
    sonar(true);
  } else if (nivelAlerta == 2) {
    sonar(millis() % 250 < 100);
  } else if (nivelAlerta == 1) {
    sonar(millis() % 600 < 100);
  } else {
    sonar(false);
  }
}

int leerValor(int i) {
  uint16_t v = trama[i] | (trama[i + 1] << 8);
  int magnitud = v & 0x7FFF;
  return (v & 0x8000) ? magnitud : -magnitud;
}

void recibir(uint8_t dato) {
  const uint8_t inicio[4] = {0xAA, 0xFF, 0x03, 0x00};

  if (n < 4) {
    if (dato == inicio[n]) {
      trama[n++] = dato;
    } else {
      n = 0;
      if (dato == 0xAA) trama[n++] = dato;
    }
    return;
  }

  trama[n++] = dato;

  if (n == 30) {
    if (trama[28] == 0x55 && trama[29] == 0xCC) {
      for (int t = 0; t < 3; t++) {
        posX[t] = leerValor(4 + t * 8);
        posY[t] = leerValor(6 + t * 8);
      }
      ultimaTrama = millis();
    }
    n = 0;
  }
}

float distancia(int x, int y) {
  return sqrt((float)x * x + (float)y * y);
}


bool seAcerca(int t) {
  int x = posX[t], y = posY[t];

  if (x == 0 && y == 0) {
    cuantas[t] = 0;
    return false;
  }

  
  if (cuantas[t] > 0) {
    int u = cuantas[t] - 1;
    if (distancia(x - histX[t][u], y - histY[t][u]) > 600) cuantas[t] = 0;
  }

  if (cuantas[t] == MUESTRAS) {
    for (int i = 1; i < MUESTRAS; i++) {
      histX[t][i - 1] = histX[t][i];
      histY[t][i - 1] = histY[t][i];
    }
    cuantas[t]--;
  }

  histX[t][cuantas[t]] = x;
  histY[t][cuantas[t]] = y;
  cuantas[t]++;

  if (cuantas[t] < MUESTRAS) return false;

  int bajadas = 0;
  for (int i = 1; i < MUESTRAS; i++) {
    float antes = distancia(histX[t][i - 1], histY[t][i - 1]);
    float ahora = distancia(histX[t][i], histY[t][i]);
    if (ahora < antes - 20) bajadas++;
    if (ahora > antes + 100) return false;
  }

  float primera = distancia(histX[t][0], histY[t][0]);
  float actual = distancia(x, y);
  bool enZona = y > 0 && abs(x) <= MAX_LADO &&
                actual >= MIN_DIST && actual <= INICIO_ALERTA;

  return enZona && bajadas >= 3 && (primera - actual) >= ACERCAMIENTO;
}

void evaluar() {
  float cercana = 0;

  for (int t = 0; t < 3; t++) {
    if (seAcerca(t)) {
      float d = distancia(posX[t], posY[t]);
      if (cercana == 0 || d < cercana) cercana = d;
    }
  }

  if (cercana > 0) {
    nivelAlerta = (cercana <= 1500) ? 3 : (cercana <= 2000) ? 2 : 1;
    const char* sonido = (nivelAlerta == 3) ? "CONTINUO" :
                         (nivelAlerta == 2) ? "PITIDO RAPIDO" : "PITIDO LENTO";
    Serial.printf(">>> ALERTA nivel %d a %.2f m | BUZZER: %s",
                  nivelAlerta, cercana / 1000.0, sonido);
  } else {
    nivelAlerta = 0;
    Serial.print("silencio | BUZZER: APAGADO");
  }

  
  for (int t = 0; t < 3; t++) {
    if (posX[t] != 0 || posY[t] != 0) {
      Serial.printf("  | obj%d: %.2f m", t + 1, distancia(posX[t], posY[t]) / 1000.0);
    }
  }
  Serial.println();
}

void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  sonar(false);

  tiraIzq.begin();
  tiraDer.begin();
  tiraIzq.setBrightness(BRILLO);
  tiraDer.setBrightness(BRILLO);
  apagar();

  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(256000, SERIAL_8N1, RADAR_RX, RADAR_TX);
  delay(1000);      
  izq.iniciar();
  der.iniciar();
  Serial.println("CascoSafe listo");
}

void loop() {
  if (izq.presionado()) cambiarModo(1);
  if (der.presionado()) cambiarModo(2);

  if (modo != 0 && millis() - ultimoPaso >= INTERVALO) {
    ultimoPaso = millis();
    animar();
  }

  while (Serial2.available()) {
    recibir(Serial2.read());
  }

  if (millis() - ultimaMuestra >= 250) {
    ultimaMuestra = millis();

    if (ultimaTrama == 0 || millis() - ultimaTrama > 500) {
      for (int t = 0; t < 3; t++) cuantas[t] = 0;
      nivelAlerta = 0;
      Serial.println("No llegan datos del radar | BUZZER: APAGADO");
    } else {
      evaluar();
    }
  }

  actualizarBuzzer();
}
