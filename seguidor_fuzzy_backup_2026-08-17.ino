/* ==================================================================
   SEGUIDOR DE LINHA - CONTROLADOR FUZZY (Mamdani-Sugeno simplificado)
   ESP32 + QTR-8RC + Ponte H + ESC (turbina)

   Substitui o PID por um controlador fuzzy PD de 2 entradas:
     - E   : erro de posicao normalizado  [-1 .. +1]
     - dE  : variacao do erro normalizada [-1 .. +1]
   Saidas:
     - U      : correcao diferencial (singletons de Sugeno)
     - Vbase  : velocidade base, reduzida automaticamente quando |U|
                cresce (o robo "freia sozinho" na entrada da curva)

   Base de regras: 7x7 = 49 regras (tabela diagonal classica).
   Como a particao triangular e' de unidade, apenas 4 regras ficam
   ativas por ciclo -> execucao muito rapida (~30 us).
   ================================================================== */

#include <Arduino.h>
#include <ESP32Servo.h>
#include <QTRSensors.h>
#include <BluetoothSerial.h>
#include <Preferences.h>
#include <cmath>

// ------------------------------------------------------------------
// Objetos globais
// ------------------------------------------------------------------
bool running = false;

BluetoothSerial SerialBT;
String btCommand = "";

QTRSensors qtr;
const uint8_t SensorCount = 8;
unsigned short qtrValues[SensorCount];

unsigned long lastSerialTime = 0;

// --- MAPEAMENTO DE PINOS ---
#define SENSOR_MARCACAO 36

int IN1 = 16;   // Motor ESQUERDO  (IN1 = frente, IN2 = re)
int IN2 = 17;
int IN3 = 19;   // Motor DIREITO   (IN3 = frente, IN4 = re)
int IN4 = 18;

#define ESC_PIN    4
#define BUZZER_PIN 2

// ------------------------------------------------------------------
// PARAMETROS AJUSTAVEIS (via Bluetooth)
// ------------------------------------------------------------------
int   SetPoint = 3500;   // centro do sensor (0..7000)

// --- Ganhos de escala do fuzzy (equivalem a Kp / Kd de um PD) ---
float KE   = 1.0f;       // ganho de entrada do erro     (>1 = mais sensivel)
float KDE  = 12.0f;      // ganho de entrada do delta erro (equivale ao KD)
float KU   = 200.0f;     // ganho de saida em PWM (equivale ao Kp geral)

// --- Velocidades ---
int   VelMax  = 200;     // PWM base em reta
int   VelMin  = 90;      // PWM base minimo em curva fechada
float FSLOW   = 1.0f;    // 0 = nao desacelera na curva / 1 = desacelera total
int   curvespeed = 230;  // PWM usado no giro sobre o eixo (perda de linha)

// --- Compensacao mecanica entre os motores (malha aberta) ---
// Se o motor direito e' mais rapido, use BAL < 1.00 (ex.: 0.94)
// Se o esquerdo e' mais rapido, use BAL > 1.00
float BAL = 1.00f;       // fator multiplicativo aplicado ao motor DIREITO

// --- Permite frear/reverter uma roda em curva fechada ---
bool  REVERSO = true;

#define MIN_ESC_SPEED 1000
#define MAX_ESC_SPEED 1200
int escSpeed = MAX_ESC_SPEED;

Servo myESC;

// ------------------------------------------------------------------
// ESTADO DO CONTROLADOR
// ------------------------------------------------------------------
float E_ant = 0.0f;              // erro normalizado anterior
int   currentLeftSpeed  = 0;
int   currentRightSpeed = 0;
float lastU = 0.0f;              // ultima saida fuzzy (para recuperacao de linha)
unsigned long lastCtrlTime = 0;

// --- Espelho das variaveis internas para a telemetria do app ---
int   monPos  = 0;
float monE    = 0.0f;
float mondE   = 0.0f;
float monU    = 0.0f;
int   monBase = 0;

// --- Stream de telemetria para o app de configuracao ---
bool          monitor = false;   // ligado/desligado pelo comando MON 1 / MON 0
int           MON_MS  = 100;     // periodo do stream em ms
unsigned long tMon    = 0;

// ==================================================================
// PERSISTENCIA NA FLASH (NVS)
// ==================================================================
// Sem isto, tudo o que voce sintoniza pelo app se perde ao desligar.
// A gravacao e' SEMPRE explicita (comando SAVE): gravar a cada movimento
// de slider desgastaria a flash a toa.
Preferences prefs;
bool nvsCarregado = false;       // true = os valores vieram da flash

void carregarNVS() {
  prefs.begin("seguidor", true);            // somente leitura
  nvsCarregado = prefs.getBool("ok", false);
  if (nvsCarregado) {
    KE         = prefs.getFloat("KE",     KE);
    KDE        = prefs.getFloat("KDE",    KDE);
    KU         = prefs.getFloat("KU",     KU);
    FSLOW      = prefs.getFloat("FSLOW",  FSLOW);
    BAL        = prefs.getFloat("BAL",    BAL);
    VelMax     = prefs.getInt  ("VELMAX", VelMax);
    VelMin     = prefs.getInt  ("VELMIN", VelMin);
    curvespeed = prefs.getInt  ("CURVE",  curvespeed);
    REVERSO    = prefs.getBool ("REV",    REVERSO);
    escSpeed   = prefs.getInt  ("ESC",    escSpeed);
  }
  prefs.end();
}

void salvarNVS() {
  prefs.begin("seguidor", false);
  prefs.putFloat("KE",     KE);
  prefs.putFloat("KDE",    KDE);
  prefs.putFloat("KU",     KU);
  prefs.putFloat("FSLOW",  FSLOW);
  prefs.putFloat("BAL",    BAL);
  prefs.putInt  ("VELMAX", VelMax);
  prefs.putInt  ("VELMIN", VelMin);
  prefs.putInt  ("CURVE",  curvespeed);
  prefs.putBool ("REV",    REVERSO);
  prefs.putInt  ("ESC",    escSpeed);
  prefs.putBool ("ok", true);
  prefs.end();
  nvsCarregado = true;
}

void apagarNVS() {
  prefs.begin("seguidor", false);
  prefs.clear();
  prefs.end();
  nvsCarregado = false;
}

// ==================================================================
//                    MOTOR FUZZY
// ==================================================================
// Particao triangular uniforme em [-1, +1] com 7 conjuntos:
//   0=NG  1=NM  2=NP  3=ZE  4=PP  5=PM  6=PG
static const uint8_t NSETS    = 7;
static const float   SET_STEP = 2.0f / (NSETS - 1);   // 0.33333

// Singletons de saida (Sugeno de ordem zero).
// Espacamento NAO uniforme: fino perto do centro, agressivo nas pontas.
static const float U_SINGLETON[NSETS] = {
  -1.00f, -0.62f, -0.28f, 0.00f, 0.28f, 0.62f, 1.00f
};

// Base de regras 49 regras -> indice do singleton de saida.
// Linhas = E (NG..PG), Colunas = dE (NG..PG)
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

// Fuzzificacao: devolve o conjunto inferior ativo e o grau de
// pertinencia do conjunto superior. mu_inferior = 1 - mu_superior.
static inline void fuzzify(float x, uint8_t &iLow, float &muHigh) {
  if (x >  1.0f) x =  1.0f;
  if (x < -1.0f) x = -1.0f;
  float pos = (x + 1.0f) / SET_STEP;          // 0 .. 6
  int   i   = (int)floorf(pos);
  if (i < 0)             i = 0;
  if (i > (int)NSETS - 2) i = NSETS - 2;
  iLow   = (uint8_t)i;
  muHigh = pos - (float)i;                    // 0 .. 1
  if (muHigh < 0.0f) muHigh = 0.0f;
  if (muHigh > 1.0f) muHigh = 1.0f;
}

// Inferencia + defuzzificacao (media ponderada / Sugeno).
// Retorna a correcao normalizada em [-1, +1].
static float fuzzyInfer(float E, float dE) {
  uint8_t iE, iD;
  float   muEh, muDh;
  fuzzify(E,  iE, muEh);
  fuzzify(dE, iD, muDh);

  const float muEl = 1.0f - muEh;
  const float muDl = 1.0f - muDh;

  // Apenas 4 regras ficam ativas (produto = t-norma)
  const float w[4] = { muEl * muDl, muEl * muDh, muEh * muDl, muEh * muDh };
  const float s[4] = {
    U_SINGLETON[ REGRAS[iE    ][iD    ] ],
    U_SINGLETON[ REGRAS[iE    ][iD + 1] ],
    U_SINGLETON[ REGRAS[iE + 1][iD    ] ],
    U_SINGLETON[ REGRAS[iE + 1][iD + 1] ]
  };

  float num = 0.0f, den = 0.0f;
  for (uint8_t k = 0; k < 4; k++) { num += w[k] * s[k]; den += w[k]; }
  return (den > 1e-6f) ? (num / den) : 0.0f;   // den == 1 na pratica
}

// ------------------------------------------------------------------
// Prototipos
// ------------------------------------------------------------------
void right_brake();
void left_brake();
void run_dif(int, int);
void stop_motor();
void desligarESC();
void ligarESC();
void Run_robot();
void processarComandoBluetooth(String);

// ==================================================================
// SETUP
// ==================================================================
void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_Seguidor_FUZZY");

  Serial.println("Inicializando (FUZZY)...");
  SerialBT.println("ESP32 Seguidor FUZZY - pronto");

  // Carrega a sintonia gravada na flash, se houver
  carregarNVS();
  Serial.println(nvsCarregado ? "Parametros carregados da flash"
                              : "Usando os parametros compilados");

  qtr.setTypeRC();
  qtr.setSensorPins((const uint8_t[]){13, 12, 14, 27, 26, 25, 33, 32}, SensorCount);

  pinMode(SENSOR_MARCACAO, INPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH); delay(50); digitalWrite(LED_BUILTIN, LOW);

  for (uint16_t i = 0; i < 400; i++) qtr.calibrate();

  digitalWrite(LED_BUILTIN, HIGH); delay(50); digitalWrite(LED_BUILTIN, LOW);
  delay(50);
  digitalWrite(LED_BUILTIN, HIGH); delay(50); digitalWrite(LED_BUILTIN, LOW);

  Serial.println("\n--- Calibracao concluida ---");
  SerialBT.println("Calibracao concluida");
  delay(500);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stop_motor();

  myESC.attach(ESC_PIN, 1000, 2000);
  desligarESC();
  delay(3000);
  ligarESC();
  delay(2000);

  lastCtrlTime = millis();
  Serial.println("Partida!");
  SerialBT.println("Sistema pronto - envie START");
}

// ==================================================================
// LOOP
// ==================================================================
void loop() {
  if (running) Run_robot();
  else         stop_motor();

  // ---------- Stream de telemetria para o app (formato CSV) ----------
  // >F,ms,pos,E,dE,U,base,pwmL,pwmR,running
  if (monitor && (millis() - tMon >= (unsigned long)MON_MS)) {
    tMon = millis();
    SerialBT.print(">F,");   SerialBT.print(tMon);
    SerialBT.print(",");     SerialBT.print(monPos);
    SerialBT.print(",");     SerialBT.print(monE, 3);
    SerialBT.print(",");     SerialBT.print(mondE, 3);
    SerialBT.print(",");     SerialBT.print(monU, 3);
    SerialBT.print(",");     SerialBT.print(monBase);
    SerialBT.print(",");     SerialBT.print(currentLeftSpeed);
    SerialBT.print(",");     SerialBT.print(currentRightSpeed);
    SerialBT.print(",");     SerialBT.println(running ? 1 : 0);
  }

  while (SerialBT.available()) {
    char c = SerialBT.read();
    if (c == '\n' || c == '\r') {
      if (btCommand.length() > 0) { processarComandoBluetooth(btCommand); btCommand = ""; }
    } else {
      btCommand += c;
    }
  }
}

// ==================================================================
// ACIONAMENTO DOS MOTORES
// ==================================================================
// Aciona um motor com sinal: valor > 0 = frente, valor < 0 = re
static inline void driveMotor(int pinFwd, int pinRev, int valor) {
  valor = constrain(valor, -255, 255);
  if (valor >= 0) { analogWrite(pinRev, 0);      analogWrite(pinFwd, valor); }
  else            { analogWrite(pinFwd, 0);      analogWrite(pinRev, -valor); }
}

// Aplica os dois lados ja com a compensacao mecanica BAL no motor direito
void run_dif(int speedL, int speedR) {
  speedR = (int)(speedR * BAL);
  speedL = constrain(speedL, REVERSO ? -255 : 0, 255);
  speedR = constrain(speedR, REVERSO ? -255 : 0, 255);
  currentLeftSpeed  = speedL;
  currentRightSpeed = speedR;
  driveMotor(IN1, IN2, speedL);
  driveMotor(IN3, IN4, speedR);
}

void right_brake() { run_dif(  curvespeed, -curvespeed ); }  // gira p/ direita
void left_brake()  { run_dif( -curvespeed,  curvespeed ); }  // gira p/ esquerda

void stop_motor() {
  currentLeftSpeed = 0; currentRightSpeed = 0;
  analogWrite(IN1, 0); analogWrite(IN2, 0);
  analogWrite(IN3, 0); analogWrite(IN4, 0);
}

void desligarESC() { myESC.writeMicroseconds(MIN_ESC_SPEED); }
void ligarESC()    { myESC.writeMicroseconds(escSpeed); }

// ==================================================================
// LOOP DE CONTROLE FUZZY
// ==================================================================
void Run_robot() {
  int position = qtr.readLineWhite(qtrValues);

  unsigned long agora = millis();
  float dt = (agora - lastCtrlTime) * 0.001f;
  if (dt <= 0.0f) dt = 0.001f;
  lastCtrlTime = agora;

  // ---------- Perda de linha: gira para o lado da ultima correcao ----------
  if (position >= 7000) { right_brake(); lastU =  1.0f; E_ant =  1.0f; return; }
  if (position <= 0)    { left_brake();  lastU = -1.0f; E_ant = -1.0f; return; }

  // ---------- 1) Normalizacao das entradas ----------
  // E em [-1,+1]; positivo = linha a direita do centro
  float E = ((float)(position - SetPoint) / (float)SetPoint) * KE;
  E = constrain(E, -1.0f, 1.0f);

  // dE normalizado pela taxa de variacao (KDE faz o papel do termo derivativo)
  float dE = ((E - E_ant) / dt) * (KDE / 100.0f);
  dE = constrain(dE, -1.0f, 1.0f);
  E_ant = E;

  // ---------- 2) Inferencia fuzzy ----------
  float U = fuzzyInfer(E, dE);       // [-1 .. +1]
  lastU = U;

  // ---------- 3) Defuzzificacao -> PWM ----------
  int correcao = (int)(U * KU);

  // Velocidade base cai conforme a "agressividade" da correcao
  float sev  = fabsf(U);                                   // severidade 0..1
  int   base = (int)(VelMax - FSLOW * sev * (VelMax - VelMin));
  base = constrain(base, 0, 255);

  int velEsq = base + correcao;
  int velDir = base - correcao;

  run_dif(velEsq, velDir);

  // ---------- Espelha o estado interno para o app ----------
  monPos = position; monE = E; mondE = dE; monU = U; monBase = base;

  // ---------- Telemetria ----------
  if (agora - lastSerialTime >= 500) {
    Serial.print("POS:");  Serial.print(position);
    Serial.print(" E:");   Serial.print(E, 3);
    Serial.print(" dE:");  Serial.print(dE, 3);
    Serial.print(" U:");   Serial.print(U, 3);
    Serial.print(" base:");Serial.print(base);
    Serial.print(" L/R:"); Serial.print(currentLeftSpeed);
    Serial.print("/");     Serial.println(currentRightSpeed);
    lastSerialTime = agora;
  }
}

// ==================================================================
// COMANDOS BLUETOOTH
// ==================================================================
void processarComandoBluetooth(String cmd) {
  cmd.trim();
  cmd.toUpperCase();

  Serial.print("BT: "); Serial.println(cmd);

  if (cmd == "START") {
    if (!running) {
      E_ant = 0; lastU = 0; lastCtrlTime = millis();
      running = true;
      ligarESC();
      SerialBT.println("Robo iniciado (START)");
    } else SerialBT.println("Ja esta em execucao");
  }
  else if (cmd == "STOP") {
    running = false;
    stop_motor();
    desligarESC();
    SerialBT.println("Robo parado (STOP)");
  }
  else if (cmd.startsWith("KE "))   { KE   = cmd.substring(3).toFloat();  SerialBT.print("KE = ");   SerialBT.println(KE, 3); }
  else if (cmd.startsWith("KDE "))  { KDE  = cmd.substring(4).toFloat();  SerialBT.print("KDE = ");  SerialBT.println(KDE, 3); }
  else if (cmd.startsWith("KU "))   { KU   = cmd.substring(3).toFloat();  SerialBT.print("KU = ");   SerialBT.println(KU, 1); }
  else if (cmd.startsWith("FSLOW ")){ FSLOW= constrain(cmd.substring(6).toFloat(), 0.0f, 1.0f);
                                      SerialBT.print("FSLOW = "); SerialBT.println(FSLOW, 2); }
  else if (cmd.startsWith("BAL "))  { BAL  = constrain(cmd.substring(4).toFloat(), 0.5f, 1.5f);
                                      SerialBT.print("BAL = ");   SerialBT.println(BAL, 3); }
  else if (cmd.startsWith("VELMAX ")) {
    int v = cmd.substring(7).toInt();
    if (v >= 0 && v <= 255) { VelMax = v; SerialBT.print("VelMax = "); SerialBT.println(VelMax); }
    else SerialBT.println("Erro: 0..255");
  }
  else if (cmd.startsWith("VELMIN ")) {
    int v = cmd.substring(7).toInt();
    if (v >= 0 && v <= 255) { VelMin = v; SerialBT.print("VelMin = "); SerialBT.println(VelMin); }
    else SerialBT.println("Erro: 0..255");
  }
  else if (cmd.startsWith("CURVE ")) {
    int v = cmd.substring(6).toInt();
    if (v >= 0 && v <= 255) { curvespeed = v; SerialBT.print("CurveSpeed = "); SerialBT.println(curvespeed); }
    else SerialBT.println("Erro: 0..255");
  }
  else if (cmd.startsWith("REV ")) {
    REVERSO = (cmd.substring(4).toInt() != 0);
    SerialBT.print("Reverso = "); SerialBT.println(REVERSO ? "ON" : "OFF");
  }
  else if (cmd.startsWith("ESCSPEED ")) {
    int v = cmd.substring(9).toInt();
    if (v >= MIN_ESC_SPEED && v <= MAX_ESC_SPEED) {
      escSpeed = v;
      if (running) ligarESC();
      SerialBT.print("ESC = "); SerialBT.println(escSpeed);
    } else SerialBT.println("Erro: ESCSPEED fora da faixa");
  }
  // ---------- Persistencia na flash ----------
  else if (cmd == "SAVE") {
    salvarNVS();
    SerialBT.println("Parametros gravados na flash");
  }
  else if (cmd == "LOAD") {
    carregarNVS();
    SerialBT.println(nvsCarregado ? "Parametros recarregados da flash"
                                  : "Nada gravado na flash");
  }
  else if (cmd == "RESET") {
    apagarNVS();
    SerialBT.println("Flash apagada - reiniciando com os padroes compilados");
    delay(300);
    ESP.restart();
  }
  // ---------- Stream de telemetria (usado pelo app de configuracao) ----------
  else if (cmd.startsWith("MONMS ")) {
    MON_MS = constrain(cmd.substring(6).toInt(), 20, 2000);
    SerialBT.print("MON_MS = "); SerialBT.println(MON_MS);
  }
  else if (cmd.startsWith("MON ")) {
    monitor = (cmd.substring(4).toInt() != 0);
    tMon = millis();
    SerialBT.print("MON = "); SerialBT.println(monitor ? "ON" : "OFF");
  }
  // ---------- Dump legivel por maquina (o app usa para sincronizar) ----------
  else if (cmd == "PARAMS") {
    SerialBT.print(">P,FW=FUZZY");
    SerialBT.print(",KE=");     SerialBT.print(KE, 4);
    SerialBT.print(",KDE=");    SerialBT.print(KDE, 4);
    SerialBT.print(",KU=");     SerialBT.print(KU, 2);
    SerialBT.print(",FSLOW=");  SerialBT.print(FSLOW, 3);
    SerialBT.print(",BAL=");    SerialBT.print(BAL, 4);
    SerialBT.print(",VELMAX="); SerialBT.print(VelMax);
    SerialBT.print(",VELMIN="); SerialBT.print(VelMin);
    SerialBT.print(",CURVE=");  SerialBT.print(curvespeed);
    SerialBT.print(",REV=");    SerialBT.print(REVERSO ? 1 : 0);
    SerialBT.print(",ESCSPEED=");SerialBT.print(escSpeed);
    SerialBT.print(",RUN=");    SerialBT.print(running ? 1 : 0);
    SerialBT.print(",NVS=");    SerialBT.print(nvsCarregado ? 1 : 0);
    SerialBT.print(",MONMS=");  SerialBT.println(MON_MS);
  }
  else if (cmd == "STATUS") {
    SerialBT.println("--- FUZZY: parametros ---");
    SerialBT.print("KE     = "); SerialBT.println(KE, 3);
    SerialBT.print("KDE    = "); SerialBT.println(KDE, 3);
    SerialBT.print("KU     = "); SerialBT.println(KU, 1);
    SerialBT.print("FSLOW  = "); SerialBT.println(FSLOW, 2);
    SerialBT.print("BAL    = "); SerialBT.println(BAL, 3);
    SerialBT.print("VelMax = "); SerialBT.println(VelMax);
    SerialBT.print("VelMin = "); SerialBT.println(VelMin);
    SerialBT.print("Curve  = "); SerialBT.println(curvespeed);
    SerialBT.print("Rev    = "); SerialBT.println(REVERSO ? "ON" : "OFF");
    SerialBT.print("ESC    = "); SerialBT.println(escSpeed);
    SerialBT.print("Run    = "); SerialBT.println(running ? "SIM" : "NAO");
    SerialBT.println("-------------------------");
  }
  else {
    SerialBT.println("Comandos: START, STOP, KE <v>, KDE <v>, KU <v>,");
    SerialBT.println("FSLOW <0-1>, BAL <0.5-1.5>, VELMAX <0-255>, VELMIN <0-255>,");
    SerialBT.println("CURVE <0-255>, REV <0|1>, ESCSPEED <1000-1200>, STATUS,");
    SerialBT.println("PARAMS, MON <0|1>, MONMS <20-2000>,");
    SerialBT.println("SAVE (grava na flash), LOAD, RESET (apaga e reinicia)");
  }
}
