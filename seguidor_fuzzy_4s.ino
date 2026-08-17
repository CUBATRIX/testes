/* ==================================================================
   SEGUIDOR DE LINHA - FUZZY COM 4 SENSORES CENTRAIS (versao rapida)
   ESP32 + QTR-8RC (sensores 3..6) + Ponte H + ESC (turbina)

   Mesmo controlador fuzzy da versao de 8 sensores, com o array
   reduzido aos 4 do meio e o caminho critico enxugado.

   >>> QUAIS SENSORES <<<
   Contagem de 1 a 8 no conector: sensores 3, 4, 5 e 6, ou seja os
   indices 2..5 do array original -> pinos 14, 27, 26, 25.
   Sao os 4 CENTRAIS, simetricos em torno do eixo do robo.
   Se voce quis dizer os indices 3..6 (pinos 27,26,25,33), troque a
   lista em PINOS_QTR -- mas note que ela fica assimetrica.

   >>> DE ONDE VEM O GANHO DE VELOCIDADE <<<
   No modo RC a QTRSensors carrega os capacitores e fica lendo os
   pinos ate o TIMEOUT acabar -- nao existe saida antecipada. Por
   isso 4 sensores levam o MESMO tempo que 8. O que corta o atraso e:

     1. TIMEOUT menor (2500 -> ~1200 us). Sozinho, corta ~50% do
        periodo do laco. Funciona porque so precisamos enxergar a
        linha: tudo mais lento que o timeout satura como "fundo".
     2. Telemetria em UMA escrita so, em vez de 9 chamadas de print.
     3. PWM por LEDC a 20 kHz em vez de analogWrite a ~1 kHz:
        menos ripple de corrente e resposta de torque mais rapida.
     4. dt medido em micros(), sem divisoes repetidas no laco.
     5. Sem String no parser de comandos (evita realocacao de heap
        no meio do controle).

   O tempo real do laco vai no ultimo campo da telemetria e no
   comando SENS -- meca em vez de acreditar.

   >>> O CUSTO DE USAR SO 4 SENSORES <<<
   O campo de visao encolhe pela metade. O robo enxerga a curva mais
   tarde e perde a linha mais facil em curva fechada. Se ele comecar
   a "fugir" nas curvas, o problema e esse, nao a sintonia.
   ================================================================== */

#include <Arduino.h>
#include <ESP32Servo.h>
#include <QTRSensors.h>
#include <BluetoothSerial.h>
#include <Preferences.h>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <cctype>

// ==================================================================
// SENSORES
// ==================================================================
static const uint8_t N_SENSORES = 4;

// Sensores 3,4,5,6 do conector = indices 2..5 do array de 8
static const uint8_t PINOS_QTR[N_SENSORES] = { 14, 27, 26, 25 };

#define POS_MAX  ((N_SENSORES - 1) * 1000)   // 3000 com 4 sensores
#define POS_MEIO (POS_MAX / 2)               // 1500

QTRSensors qtr;
uint16_t qtrValues[N_SENSORES];

// ==================================================================
// PINOS
// ==================================================================
#define SENSOR_MARCACAO 36

#define IN1 16   // Motor ESQUERDO (IN1 = frente, IN2 = re)
#define IN2 17
#define IN3 19   // Motor DIREITO  (IN3 = frente, IN4 = re)
#define IN4 18

#define ESC_PIN    4
#define BUZZER_PIN 2

// ==================================================================
// PWM DOS MOTORES (LEDC direto, 20 kHz)
// ==================================================================
#define PWM_FREQ 20000
#define PWM_RES  8

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  static inline void pwmInit(uint8_t pino)  { ledcAttach(pino, PWM_FREQ, PWM_RES); }
  static inline void pwmSet(uint8_t pino, uint8_t duty) { ledcWrite(pino, duty); }
#else
  // Core 2.x: canal fixo por pino. Usamos os canais 12..15 de proposito --
  // a ESP32Servo aloca canais a partir do 0, entao nao ha colisao com o ESC.
  static inline uint8_t canalDe(uint8_t pino) {
    switch (pino) { case IN1: return 12; case IN2: return 13;
                    case IN3: return 14; default:  return 15; }
  }
  static inline void pwmInit(uint8_t pino) {
    uint8_t ch = canalDe(pino);
    ledcSetup(ch, PWM_FREQ, PWM_RES);
    ledcAttachPin(pino, ch);
  }
  static inline void pwmSet(uint8_t pino, uint8_t duty) { ledcWrite(canalDe(pino), duty); }
#endif

// ==================================================================
// PARAMETROS AJUSTAVEIS
// ==================================================================
int   SetPoint = POS_MEIO;   // centro do array (0..3000)

// --- Ganhos do fuzzy ---
float KE   = 1.0f;       // ganho de entrada do erro
float KDE  = 12.0f;      // ganho de entrada do delta erro (~KD)
float KU   = 200.0f;     // ganho de saida em PWM (~ganho geral)

// --- Velocidades ---
int   VelMax = 200;      // PWM base em reta
int   VelMin = 90;       // PWM base minimo em curva fechada
float FSLOW  = 1.0f;     // 0 = nao desacelera / 1 = desacelera total
int   curvespeed = 230;  // PWM do giro sobre o eixo (linha perdida)

// --- Mecanica ---
float BAL = 1.00f;       // trim do motor DIREITO
bool  REVERSO = true;    // permite roda em re na curva fechada

// --- Leitura dos sensores ---
int   QTR_TIMEOUT = 1200; // us. 0 = automatico a partir da calibracao
int   LIMIAR = 120;       // sinal minimo para considerar que ve a linha
int   RUIDO  = 50;        // abaixo disto o sensor nao entra na media
bool  LINHA_BRANCA = true;// true = linha clara em fundo escuro

// --- Turbina ---
#define MIN_ESC_SPEED 1000
#define MAX_ESC_SPEED 1200
int escSpeed = MAX_ESC_SPEED;
Servo myESC;

// --- Depuracao pela USB (custa tempo: deixe desligado na pista) ---
bool DBG = false;

// ==================================================================
// ESTADO
// ==================================================================
bool running = false;

BluetoothSerial SerialBT;
char btBuf[64];              // buffer fixo: sem String, sem heap no laco
uint8_t btLen = 0;

float E_ant = 0.0f;
float lastU = 0.0f;          // sinal da ultima correcao (recuperacao de linha)
int   currentLeftSpeed = 0;
int   currentRightSpeed = 0;

uint32_t tCtrlAnt = 0;       // micros do ciclo anterior
uint32_t loopUs   = 0;       // duracao do ultimo ciclo de controle

// Espelho para a telemetria
int   monPos  = 0;
float monE = 0, mondE = 0, monU = 0;
int   monBase = 0;

// Constantes derivadas (recalculadas so quando o parametro muda)
float INV_SETPOINT = 1.0f / (float)POS_MEIO;
float KDE_ESC      = 12.0f * 0.01f;

static inline void recalcularDerivados() {
  INV_SETPOINT = (SetPoint != 0) ? (1.0f / (float)SetPoint) : 0.0f;
  KDE_ESC      = KDE * 0.01f;
}

// Telemetria para o app
bool     monitor = false;
int      MON_MS  = 100;
uint32_t tMon    = 0;

// ==================================================================
// PERSISTENCIA NA FLASH (NVS)
// ==================================================================
Preferences prefs;
bool nvsCarregado = false;

void carregarNVS() {
  prefs.begin("seguidor4", true);
  nvsCarregado = prefs.getBool("ok", false);
  if (nvsCarregado) {
    KE           = prefs.getFloat("KE",      KE);
    KDE          = prefs.getFloat("KDE",     KDE);
    KU           = prefs.getFloat("KU",      KU);
    FSLOW        = prefs.getFloat("FSLOW",   FSLOW);
    BAL          = prefs.getFloat("BAL",     BAL);
    VelMax       = prefs.getInt  ("VELMAX",  VelMax);
    VelMin       = prefs.getInt  ("VELMIN",  VelMin);
    curvespeed   = prefs.getInt  ("CURVE",   curvespeed);
    REVERSO      = prefs.getBool ("REV",     REVERSO);
    escSpeed     = prefs.getInt  ("ESC",     escSpeed);
    QTR_TIMEOUT  = prefs.getInt  ("TIMEOUT", QTR_TIMEOUT);
    LIMIAR       = prefs.getInt  ("LIMIAR",  LIMIAR);
    RUIDO        = prefs.getInt  ("RUIDO",   RUIDO);
    LINHA_BRANCA = prefs.getBool ("WHITE",   LINHA_BRANCA);
    SetPoint     = prefs.getInt  ("SETPOINT",SetPoint);
  }
  prefs.end();
  recalcularDerivados();
}

void salvarNVS() {
  prefs.begin("seguidor4", false);
  prefs.putFloat("KE",      KE);
  prefs.putFloat("KDE",     KDE);
  prefs.putFloat("KU",      KU);
  prefs.putFloat("FSLOW",   FSLOW);
  prefs.putFloat("BAL",     BAL);
  prefs.putInt  ("VELMAX",  VelMax);
  prefs.putInt  ("VELMIN",  VelMin);
  prefs.putInt  ("CURVE",   curvespeed);
  prefs.putBool ("REV",     REVERSO);
  prefs.putInt  ("ESC",     escSpeed);
  prefs.putInt  ("TIMEOUT", QTR_TIMEOUT);
  prefs.putInt  ("LIMIAR",  LIMIAR);
  prefs.putInt  ("RUIDO",   RUIDO);
  prefs.putBool ("WHITE",   LINHA_BRANCA);
  prefs.putInt  ("SETPOINT",SetPoint);
  prefs.putBool ("ok", true);
  prefs.end();
  nvsCarregado = true;
}

void apagarNVS() {
  prefs.begin("seguidor4", false);
  prefs.clear();
  prefs.end();
  nvsCarregado = false;
}

// ==================================================================
//                       MOTOR FUZZY
// ==================================================================
// Particao triangular uniforme em [-1,+1], 7 conjuntos:
//   0=NG 1=NM 2=NP 3=ZE 4=PP 5=PM 6=PG
static const uint8_t NSETS = 7;
static const float   INV_STEP = (NSETS - 1) / 2.0f;   // 3.0 -> multiplica em vez de dividir

static const float U_SINGLETON[NSETS] = {
  -1.00f, -0.62f, -0.28f, 0.00f, 0.28f, 0.62f, 1.00f
};

//                              dE:  NG NM NP ZE PP PM PG
static const uint8_t REGRAS[NSETS][NSETS] = {
  /* E = NG */                 {  0, 0, 0, 0, 1, 2, 3 },
  /* E = NM */                 {  0, 0, 0, 1, 2, 3, 4 },
  /* E = NP */                 {  0, 0, 1, 2, 3, 4, 5 },
  /* E = ZE */                 {  0, 1, 2, 3, 4, 5, 6 },
  /* E = PP */                 {  1, 2, 3, 4, 5, 6, 6 },
  /* E = PM */                 {  2, 3, 4, 5, 6, 6, 6 },
  /* E = PG */                 {  3, 4, 5, 6, 6, 6, 6 }
};

// Fuzzificacao. Como (x+1) e' sempre >= 0, o cast para int ja e' o piso:
// da para trocar floorf() por truncagem.
static inline void fuzzify(float x, uint8_t &iLow, float &muHigh) {
  if (x >  1.0f) x =  1.0f;
  if (x < -1.0f) x = -1.0f;
  float pos = (x + 1.0f) * INV_STEP;          // 0 .. 6
  int   i   = (int)pos;
  if (i > (int)NSETS - 2) i = NSETS - 2;
  iLow   = (uint8_t)i;
  muHigh = pos - (float)i;
}

// Inferencia + defuzzificacao Sugeno. A particao e' de unidade, entao
// a soma dos pesos vale 1 e a divisao final e' dispensavel.
static float fuzzyInfer(float E, float dE) {
  uint8_t iE, iD;
  float   muEh, muDh;
  fuzzify(E,  iE, muEh);
  fuzzify(dE, iD, muDh);

  const float muEl = 1.0f - muEh;
  const float muDl = 1.0f - muDh;

  return muEl * muDl * U_SINGLETON[ REGRAS[iE    ][iD    ] ]
       + muEl * muDh * U_SINGLETON[ REGRAS[iE    ][iD + 1] ]
       + muEh * muDl * U_SINGLETON[ REGRAS[iE + 1][iD    ] ]
       + muEh * muDh * U_SINGLETON[ REGRAS[iE + 1][iD + 1] ];
}

// ==================================================================
// PROTOTIPOS
// ==================================================================
void run_dif(int, int);
void stop_motor();
void desligarESC();
void ligarESC();
void Run_robot();
void processarComando(char *cmd);
void calibrarSensores();

// ==================================================================
// SETUP
// ==================================================================
void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_Seguidor_FUZZY4");

  Serial.println("Inicializando (FUZZY 4 sensores)...");
  SerialBT.println("ESP32 Seguidor FUZZY-4S - pronto");

  carregarNVS();
  Serial.println(nvsCarregado ? "Parametros carregados da flash"
                              : "Usando os parametros compilados");

  // --- Motores primeiro: garante PWM 0 antes de qualquer coisa ---
  pwmInit(IN1); pwmInit(IN2); pwmInit(IN3); pwmInit(IN4);
  stop_motor();

  // --- Sensores ---
  qtr.setTypeRC();
  qtr.setSensorPins(PINOS_QTR, N_SENSORES);

  pinMode(SENSOR_MARCACAO, INPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH); delay(50); digitalWrite(LED_BUILTIN, LOW);

  calibrarSensores();

  digitalWrite(LED_BUILTIN, HIGH); delay(50); digitalWrite(LED_BUILTIN, LOW);
  delay(50);
  digitalWrite(LED_BUILTIN, HIGH); delay(50); digitalWrite(LED_BUILTIN, LOW);

  Serial.println("\n--- Calibracao concluida ---");
  SerialBT.printf("Calibracao concluida. Timeout = %u us\n", qtr.getTimeout());
  delay(300);

  // --- Turbina ---
  myESC.attach(ESC_PIN, 1000, 2000);
  desligarESC();
  delay(3000);
  ligarESC();
  delay(2000);

  tCtrlAnt = micros();
  Serial.println("Partida!");
  SerialBT.println("Sistema pronto - envie START");
}

// ==================================================================
// TIMEOUT DOS SENSORES + CALIBRACAO
// ==================================================================
// CUIDADO: a calibracao guarda min/max NA ESCALA DO TIMEOUT VIGENTE.
// Trocar o timeout depois de calibrar desloca todos os valores
// calibrados. Por isso o timeout e' sempre definido ANTES da
// calibracao definitiva, e trocar o timeout obriga a recalibrar.

static void amostrarCalibracao(uint16_t n) {
  for (uint16_t i = 0; i < n; i++) qtr.calibrate();
}

// Deriva o timeout a partir de uma sondagem previa.
// Linha CLARA em fundo escuro: a linha descarrega rapido (tempo pequeno)
// e o fundo devagar. Nao precisamos medir o fundo com precisao -- basta
// que ele sature. Da para cortar o timeout para pouco acima do pior
// tempo visto SOBRE A LINHA.
// Linha ESCURA em fundo claro: a linha e' justamente a lenta, entao nao
// da para cortar sem perder o sinal -- fica no maximo.
static uint16_t timeoutDerivado() {
  if (!qtr.calibrationOn.initialized) return 2500;

  if (!LINHA_BRANCA) return 2500;

  uint16_t piorClaro = 0;
  for (uint8_t i = 0; i < N_SENSORES; i++) {
    uint16_t v = qtr.calibrationOn.minimum[i];
    if (v > piorClaro) piorClaro = v;
  }

  int alvo = (int)piorClaro * 4;      // folga de 4x para os tons de transicao
  if (alvo < 600)  alvo = 600;
  if (alvo > 2500) alvo = 2500;
  return (uint16_t)alvo;
}

// Calibracao completa. Em modo automatico faz duas fases: uma sondagem
// para descobrir a faixa real, e a calibracao definitiva ja no timeout
// escolhido.
void calibrarSensores() {
  if (QTR_TIMEOUT > 0) {
    qtr.setTimeout((uint16_t)QTR_TIMEOUT);
    qtr.resetCalibration();
    amostrarCalibracao(400);
    return;
  }

  // --- Fase 1: sondagem no timeout maximo ---
  qtr.setTimeout(2500);
  qtr.resetCalibration();
  amostrarCalibracao(150);

  // --- Fase 2: calibracao definitiva no timeout derivado ---
  uint16_t t = timeoutDerivado();
  Serial.printf("Timeout automatico: %u us\n", t);
  qtr.setTimeout(t);
  qtr.resetCalibration();
  amostrarCalibracao(400);
}

// ==================================================================
// LEITURA DA LINHA
// ==================================================================
// Media ponderada propria, em vez de readLineWhite(). Motivos:
//   - a biblioteca guarda um "ultimo lado" interno que atrapalha com
//     poucos sensores;
//   - aqui a perda de linha e detectada pelo SINAL (LIMIAR), nao por
//     a posicao ter batido no extremo -- com 4 sensores o extremo e
//     alcancado o tempo todo em curva normal.
// Devolve 0..POS_MAX, ou -1 se nao ha linha sob o array.
static int lerPosicao() {
  qtr.readCalibrated(qtrValues);

  uint32_t soma = 0, pesos = 0;
  uint16_t maior = 0;

  for (uint8_t i = 0; i < N_SENSORES; i++) {
    uint16_t v = qtrValues[i];
    if (LINHA_BRANCA) v = 1000 - v;      // linha clara vira "sinal alto"
    qtrValues[i] = v;                    // guarda normalizado (comando SENS)
    if (v > maior) maior = v;
    if (v > (uint16_t)RUIDO) {
      soma  += (uint32_t)v * (uint32_t)(i * 1000);
      pesos += v;
    }
  }

  if (maior < (uint16_t)LIMIAR || pesos == 0) return -1;   // linha perdida
  return (int)(soma / pesos);
}

// ==================================================================
// LOOP
// ==================================================================
void loop() {
  if (running) Run_robot();
  else         stop_motor();

  uint32_t agoraMs = millis();

  // ---------- Telemetria: UMA escrita, nao 9 prints ----------
  // >F,ms,pos,E,dE,U,base,pwmL,pwmR,running,loop_us
  if (monitor && (agoraMs - tMon >= (uint32_t)MON_MS)) {
    tMon = agoraMs;
    char buf[112];
    int n = snprintf(buf, sizeof(buf),
                     ">F,%lu,%d,%.3f,%.3f,%.3f,%d,%d,%d,%d,%lu\n",
                     (unsigned long)tMon, monPos, monE, mondE, monU, monBase,
                     currentLeftSpeed, currentRightSpeed, running ? 1 : 0,
                     (unsigned long)loopUs);
    if (n > 0) SerialBT.write((const uint8_t *)buf, (size_t)n);
  }

  // ---------- Comandos: buffer fixo, sem String ----------
  while (SerialBT.available()) {
    char c = (char)SerialBT.read();
    if (c == '\n' || c == '\r') {
      if (btLen > 0) { btBuf[btLen] = '\0'; processarComando(btBuf); btLen = 0; }
    } else if (btLen < sizeof(btBuf) - 1) {
      btBuf[btLen++] = c;
    }
  }
}

// ==================================================================
// ACIONAMENTO
// ==================================================================
static inline void driveMotor(uint8_t pinFwd, uint8_t pinRev, int valor) {
  if (valor > 255)  valor = 255;
  if (valor < -255) valor = -255;
  if (valor >= 0) { pwmSet(pinRev, 0); pwmSet(pinFwd, (uint8_t)valor); }
  else            { pwmSet(pinFwd, 0); pwmSet(pinRev, (uint8_t)(-valor)); }
}

void run_dif(int speedL, int speedR) {
  speedR = (int)(speedR * BAL);
  const int piso = REVERSO ? -255 : 0;
  if (speedL < piso) speedL = piso;  if (speedL > 255) speedL = 255;
  if (speedR < piso) speedR = piso;  if (speedR > 255) speedR = 255;
  currentLeftSpeed  = speedL;
  currentRightSpeed = speedR;
  driveMotor(IN1, IN2, speedL);
  driveMotor(IN3, IN4, speedR);
}

void stop_motor() {
  currentLeftSpeed = 0; currentRightSpeed = 0;
  pwmSet(IN1, 0); pwmSet(IN2, 0); pwmSet(IN3, 0); pwmSet(IN4, 0);
}

void desligarESC() { myESC.writeMicroseconds(MIN_ESC_SPEED); }
void ligarESC()    { myESC.writeMicroseconds(escSpeed); }

// ==================================================================
// CONTROLE FUZZY
// ==================================================================
void Run_robot() {
  const uint32_t t0 = micros();

  int position = lerPosicao();

  float dt = (t0 - tCtrlAnt) * 1e-6f;
  if (dt < 1e-4f) dt = 1e-4f;
  tCtrlAnt = t0;

  // ---------- Linha perdida: gira para o lado da ultima correcao ----------
  if (position < 0) {
    if (lastU >= 0.0f) run_dif( curvespeed, -curvespeed);   // gira p/ direita
    else               run_dif(-curvespeed,  curvespeed);   // gira p/ esquerda
    E_ant  = (lastU >= 0.0f) ? 1.0f : -1.0f;
    monPos = (lastU >= 0.0f) ? POS_MAX : 0;
    loopUs = micros() - t0;
    return;
  }

  // ---------- 1) Normalizacao ----------
  float E = (float)(position - SetPoint) * INV_SETPOINT * KE;
  if (E >  1.0f) E =  1.0f;
  if (E < -1.0f) E = -1.0f;

  float dE = ((E - E_ant) / dt) * KDE_ESC;
  if (dE >  1.0f) dE =  1.0f;
  if (dE < -1.0f) dE = -1.0f;
  E_ant = E;

  // ---------- 2) Inferencia ----------
  const float U = fuzzyInfer(E, dE);
  lastU = U;

  // ---------- 3) Defuzzificacao -> PWM ----------
  const int correcao = (int)(U * KU);
  const float sev = fabsf(U);
  int base = (int)(VelMax - FSLOW * sev * (VelMax - VelMin));
  if (base < 0)   base = 0;
  if (base > 255) base = 255;

  run_dif(base + correcao, base - correcao);

  monPos = position; monE = E; mondE = dE; monU = U; monBase = base;
  loopUs = micros() - t0;

  if (DBG) {
    static uint32_t tDbg = 0;
    if (millis() - tDbg >= 500) {
      tDbg = millis();
      Serial.printf("POS:%d E:%.3f dE:%.3f U:%.3f base:%d L/R:%d/%d loop:%luus\n",
                    position, E, dE, U, base,
                    currentLeftSpeed, currentRightSpeed, (unsigned long)loopUs);
    }
  }
}

// ==================================================================
// COMANDOS BLUETOOTH
// ==================================================================
// Parser sobre char*: sem String, sem alocacao dinamica.
static bool comeca(const char *s, const char *pref, const char **resto) {
  size_t n = strlen(pref);
  if (strncmp(s, pref, n) == 0) { *resto = s + n; return true; }
  return false;
}

void processarComando(char *cmd) {
  // trim + maiusculas no proprio buffer
  char *ini = cmd;
  while (*ini == ' ') ini++;
  for (char *p = ini; *p; p++) *p = toupper((unsigned char)*p);
  for (int i = (int)strlen(ini) - 1; i >= 0 && ini[i] == ' '; i--) ini[i] = '\0';

  const char *arg;

  if (strcmp(ini, "START") == 0) {
    if (!running) {
      E_ant = 0; lastU = 0; tCtrlAnt = micros();
      running = true;
      ligarESC();
      SerialBT.println("Robo iniciado (START)");
    } else SerialBT.println("Ja esta em execucao");
  }
  else if (strcmp(ini, "STOP") == 0) {
    running = false;
    stop_motor();
    desligarESC();
    SerialBT.println("Robo parado (STOP)");
  }
  // ---------- Fuzzy ----------
  else if (comeca(ini, "KE ",    &arg)) { KE  = atof(arg); SerialBT.printf("KE = %.3f\n", KE); }
  else if (comeca(ini, "KDE ",   &arg)) { KDE = atof(arg); recalcularDerivados();
                                          SerialBT.printf("KDE = %.3f\n", KDE); }
  else if (comeca(ini, "KU ",    &arg)) { KU  = atof(arg); SerialBT.printf("KU = %.1f\n", KU); }
  else if (comeca(ini, "FSLOW ", &arg)) { FSLOW = constrain((float)atof(arg), 0.0f, 1.0f);
                                          SerialBT.printf("FSLOW = %.2f\n", FSLOW); }
  else if (comeca(ini, "BAL ",   &arg)) { BAL = constrain((float)atof(arg), 0.5f, 1.5f);
                                          SerialBT.printf("BAL = %.3f\n", BAL); }
  // ---------- Velocidades ----------
  else if (comeca(ini, "VELMAX ", &arg)) { VelMax = constrain(atoi(arg), 0, 255);
                                           SerialBT.printf("VelMax = %d\n", VelMax); }
  else if (comeca(ini, "VELMIN ", &arg)) { VelMin = constrain(atoi(arg), 0, 255);
                                           SerialBT.printf("VelMin = %d\n", VelMin); }
  else if (comeca(ini, "CURVE ",  &arg)) { curvespeed = constrain(atoi(arg), 0, 255);
                                           SerialBT.printf("CurveSpeed = %d\n", curvespeed); }
  else if (comeca(ini, "REV ",    &arg)) { REVERSO = (atoi(arg) != 0);
                                           SerialBT.printf("Reverso = %s\n", REVERSO ? "ON" : "OFF"); }
  // ---------- Sensores ----------
  else if (comeca(ini, "TIMEOUT ", &arg)) {
    int v = atoi(arg);
    QTR_TIMEOUT = (v == 0) ? 0 : constrain(v, 300, 3000);
    bool estava = running;
    running = false;
    stop_motor();
    calibrarSensores();          // trocar o timeout invalida a calibracao
    running = estava;
    SerialBT.printf("Timeout = %u us%s - RECALIBRADO\n", qtr.getTimeout(),
                    QTR_TIMEOUT == 0 ? " (automatico)" : "");
    SerialBT.println("Passe o robo sobre a linha e mande CAL se precisar refazer.");
  }
  else if (strcmp(ini, "CAL") == 0) {
    bool estava = running;
    running = false;
    stop_motor();
    SerialBT.println("Calibrando: passe o array sobre a linha e o fundo...");
    calibrarSensores();
    running = estava;
    SerialBT.printf("Calibracao refeita. Timeout = %u us\n", qtr.getTimeout());
  }
  else if (comeca(ini, "LIMIAR ", &arg)) { LIMIAR = constrain(atoi(arg), 0, 1000);
                                           SerialBT.printf("Limiar = %d\n", LIMIAR); }
  else if (comeca(ini, "RUIDO ",  &arg)) { RUIDO = constrain(atoi(arg), 0, 1000);
                                           SerialBT.printf("Ruido = %d\n", RUIDO); }
  else if (comeca(ini, "WHITE ",  &arg)) {
    LINHA_BRANCA = (atoi(arg) != 0);
    SerialBT.printf("Linha = %s\n", LINHA_BRANCA ? "BRANCA" : "PRETA");
    if (QTR_TIMEOUT == 0)
      SerialBT.println("Timeout automatico depende disso - mande CAL.");
  }
  else if (comeca(ini, "SETPOINT ", &arg)) { SetPoint = constrain(atoi(arg), 1, POS_MAX);
                                             recalcularDerivados();
                                             SerialBT.printf("SetPoint = %d\n", SetPoint); }
  else if (comeca(ini, "DBG ", &arg)) { DBG = (atoi(arg) != 0);
                                        SerialBT.printf("Debug USB = %s\n", DBG ? "ON" : "OFF"); }
  // ---------- Turbina ----------
  else if (comeca(ini, "ESCSPEED ", &arg)) {
    int v = atoi(arg);
    if (v >= MIN_ESC_SPEED && v <= MAX_ESC_SPEED) {
      escSpeed = v;
      if (running) ligarESC();
      SerialBT.printf("ESC = %d\n", escSpeed);
    } else SerialBT.println("Erro: ESCSPEED fora da faixa");
  }
  // ---------- Diagnostico dos sensores ----------
  else if (strcmp(ini, "SENS") == 0) {
    uint32_t t0 = micros();
    int pos = lerPosicao();
    uint32_t dtLeitura = micros() - t0;

    SerialBT.println("--- Sensores 3..6 ---");
    SerialBT.printf("Timeout   : %u us\n", qtr.getTimeout());
    SerialBT.printf("Leitura   : %lu us\n", (unsigned long)dtLeitura);
    SerialBT.printf("Ciclo total: %lu us\n", (unsigned long)loopUs);
    SerialBT.printf("Posicao   : %d (0..%d, centro %d)\n", pos, POS_MAX, SetPoint);
    for (uint8_t i = 0; i < N_SENSORES; i++) {
      SerialBT.printf("  s%d (pino %2u): sinal %4u | calib min %4u max %4u\n",
                      i + 3, PINOS_QTR[i], qtrValues[i],
                      qtr.calibrationOn.initialized ? qtr.calibrationOn.minimum[i] : 0,
                      qtr.calibrationOn.initialized ? qtr.calibrationOn.maximum[i] : 0);
    }
    SerialBT.println("Sinal alto = esta vendo a linha.");
    SerialBT.println("---------------------");
  }
  // ---------- Flash ----------
  else if (strcmp(ini, "SAVE") == 0) { salvarNVS(); SerialBT.println("Parametros gravados na flash"); }
  else if (strcmp(ini, "LOAD") == 0) {
    uint16_t antes = qtr.getTimeout();
    carregarNVS();
    SerialBT.println(nvsCarregado ? "Parametros recarregados da flash"
                                  : "Nada gravado na flash");
    // O timeout gravado pode diferir do que esta valendo. Nao troco sozinho
    // porque isso invalidaria a calibracao atual sem aviso.
    if (nvsCarregado && QTR_TIMEOUT > 0 && (uint16_t)QTR_TIMEOUT != antes) {
      SerialBT.printf("Atencao: timeout da flash (%d us) difere do atual (%u us). "
                      "Mande CAL para aplicar e recalibrar.\n", QTR_TIMEOUT, antes);
    }
  }
  else if (strcmp(ini, "RESET") == 0) {
    apagarNVS();
    SerialBT.println("Flash apagada - reiniciando com os padroes compilados");
    delay(300);
    ESP.restart();
  }
  // ---------- Telemetria ----------
  else if (comeca(ini, "MONMS ", &arg)) { MON_MS = constrain(atoi(arg), 20, 2000);
                                          SerialBT.printf("MON_MS = %d\n", MON_MS); }
  else if (comeca(ini, "MON ",   &arg)) { monitor = (atoi(arg) != 0); tMon = millis();
                                          SerialBT.printf("MON = %s\n", monitor ? "ON" : "OFF"); }
  // ---------- Dump para o app ----------
  else if (strcmp(ini, "PARAMS") == 0) {
    char buf[288];
    int n = snprintf(buf, sizeof(buf),
      ">P,FW=FUZZY,KE=%.4f,KDE=%.4f,KU=%.2f,FSLOW=%.3f,BAL=%.4f,"
      "VELMAX=%d,VELMIN=%d,CURVE=%d,REV=%d,ESCSPEED=%d,"
      "TIMEOUT=%u,LIMIAR=%d,RUIDO=%d,WHITE=%d,SETPOINT=%d,"
      "RUN=%d,NVS=%d,MONMS=%d\n",
      KE, KDE, KU, FSLOW, BAL, VelMax, VelMin, curvespeed, REVERSO ? 1 : 0, escSpeed,
      qtr.getTimeout(), LIMIAR, RUIDO, LINHA_BRANCA ? 1 : 0, SetPoint,
      running ? 1 : 0, nvsCarregado ? 1 : 0, MON_MS);
    if (n > 0) SerialBT.write((const uint8_t *)buf, (size_t)n);
  }
  else if (strcmp(ini, "STATUS") == 0) {
    SerialBT.println("--- FUZZY 4 SENSORES ---");
    SerialBT.printf("KE=%.3f  KDE=%.3f  KU=%.1f  FSLOW=%.2f\n", KE, KDE, KU, FSLOW);
    SerialBT.printf("VelMax=%d  VelMin=%d  Curve=%d  BAL=%.3f  Rev=%s\n",
                    VelMax, VelMin, curvespeed, BAL, REVERSO ? "ON" : "OFF");
    SerialBT.printf("Timeout=%u us  Limiar=%d  Ruido=%d  Linha=%s\n",
                    qtr.getTimeout(), LIMIAR, RUIDO, LINHA_BRANCA ? "BRANCA" : "PRETA");
    SerialBT.printf("SetPoint=%d (0..%d)  ESC=%d\n", SetPoint, POS_MAX, escSpeed);
    SerialBT.printf("Ciclo=%lu us  Run=%s  Flash=%s\n",
                    (unsigned long)loopUs, running ? "SIM" : "NAO",
                    nvsCarregado ? "gravada" : "vazia");
    SerialBT.println("------------------------");
  }
  else {
    SerialBT.println("Comandos:");
    SerialBT.println("START, STOP, STATUS, SENS, CAL, PARAMS");
    SerialBT.println("Fuzzy:    KE KDE KU FSLOW");
    SerialBT.println("Motores:  VELMAX VELMIN CURVE BAL REV");
    SerialBT.println("Sensores: TIMEOUT (0=auto) LIMIAR RUIDO WHITE SETPOINT");
    SerialBT.println("Flash:    SAVE LOAD RESET");
    SerialBT.println("Outros:   MON <0|1> MONMS <ms> DBG <0|1> ESCSPEED");
  }
}
