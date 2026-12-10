#include <Arduino.h>
#include "BluetoothSerial.h"
#include <ArduinoJson.h>
#include <Preferences.h>

// Instâncias
BluetoothSerial SerialBT;
Preferences memoria;
SemaphoreHandle_t mutexDados = nullptr;

// --- PINOS ---
const int PINO_BICO = 33;      // Entrada do optoacoplador do Bico Injetor
const int PINO_VSS = 27;       // Entrada do optoacoplador do VSS (Velocidade)
const int PINO_BOIA = 32;      // Entrada do módulo 0-25V da Bóia
const int PINO_POS_CHAVE = 25; // Entrada do optoacoplador do Pós-Chave (12V)

// --- CONFIGURAÇÕES E CONSTANTES DO ASTRA 2.0 8V ---
const int NUMERO_BICOS = 4;
const float VAZAO_BICO_ML_MS = 0.0035;
const float PULSOS_VSS_POR_METRO = 16.95;  // Padrão real corrigido da linha GM
const float CAPACIDADE_TANQUE_LITROS = 52.0;

// --- CALIBRAÇÃO MULTI-PONTOS E FILTRO DA BÓIA (EM mV NO GPIO 32) ---
const int NUM_PONTOS_BOIA = 6;
const float tabelaMvBoia[NUM_PONTOS_BOIA] = {
  405.0,   // 1/1 Tanque Cheio
  610.0,   // 3/4 Tanque
  900.0,   // 1/2 Tanque
  1220.0,  // 1/4 Tanque
  1395.0,  // Início da Reserva
  1480.0   // Tanque Vazio
};

const float tabelaLitrosBoia[NUM_PONTOS_BOIA] = {
  52.0,    // 1/1
  39.0,    // 3/4
  26.0,    // 1/2
  13.0,    // 1/4
  6.0,     // Início da Reserva
  0.0      // Vazio
};

const float ALFA_FILTRO_BOIA = 0.05;
float mvBoiaFiltrado = 0.0;

// --- DEBOUNCE DO PÓS-CHAVE ---
const unsigned long DEBOUNCE_POS_CHAVE_MS = 500;
unsigned long inicioChaveDesligada = 0;
bool aguardandoEstabilizarDesligado = false;

// --- CONFIGURAÇÃO DA MÉDIA MÓVEL (INSTANTÂNEO) ---
const int TAMANHO_AMOSTRAS = 3;
float historicoMicrosBico[TAMANHO_AMOSTRAS] = {0};
int indiceAmostra = 0;

// --- ESTRUTURA PARA CONTROLAR AS TRIPS ---
struct DadosTrip {
  float distanciaMetros = 0.0;
  float litrosConsumidos = 0.0;
  unsigned long tempoSegundos = 0;
};

DadosTrip tripA;
DadosTrip tripB;
DadosTrip tripTotal; // [NOVO] Acumulador total (cidade + viagem)

// --- VARIÁVEIS COMPARTILHADAS E ESTADOS ---
volatile unsigned long tempoTotalInjecaoMicros = 0;
volatile unsigned long contadorPulsosVSS = 0;
volatile unsigned long tempoInicioPulsoBico = 0;
volatile unsigned long ultimoTempoVSS = 0;

bool bluetoothConectado = false;
bool dadosSalvos = false;

unsigned long tempoUltimoEnvioBT = 0;
const unsigned long INTERVALO_ENVIO_BT = 1000;

// Dados processados (Globais protegidos por mutexDados)
float velocidadeKmH = 0.0;
float consumoCalculado = 0.0;
const char* unidadeConsumo = "L/h";
float nivelTanquePorcento = 0.0;
float litrosRestantesTanque = 0.0;
float autonomiaEstimadaKm = 0.0;
bool emCutOff = false;

// --- INTERRUPÇÕES ---
void IRAM_ATTR interpBico() {
  if (digitalRead(PINO_BICO) == LOW) {
    tempoInicioPulsoBico = micros();
  } else {
    if (tempoInicioPulsoBico > 0) {
      tempoTotalInjecaoMicros += (micros() - tempoInicioPulsoBico);
      tempoInicioPulsoBico = 0;
    }
  }
}

void IRAM_ATTR interpVSS() {
  unsigned long tempoAtual = micros();
  if (tempoAtual - ultimoTempoVSS > 500) {
    contadorPulsosVSS++;
    ultimoTempoVSS = tempoAtual;
  }
}

// --- FUNÇÕES AUXILIARES ---
float calcularMediaBico(float novoValor) {
  historicoMicrosBico[indiceAmostra] = novoValor;
  indiceAmostra = (indiceAmostra + 1) % TAMANHO_AMOSTRAS;

  float soma = 0;
  for (int i = 0; i < TAMANHO_AMOSTRAS; i++) {
    soma += historicoMicrosBico[i];
  }
  return soma / (float)TAMANHO_AMOSTRAS;
}

float microsParaLitros(float microsAcumulados) {
  float msAbertoUnicoBico = microsAcumulados / 1000.0;
  return (msAbertoUnicoBico * VAZAO_BICO_ML_MS * NUMERO_BICOS) / 1000.0;
}

float lerMvBoia() {
  uint32_t somaMv = 0;
  for (int i = 0; i < 16; i++) {
    somaMv += analogReadMilliVolts(PINO_BOIA);
  }
  return somaMv / 16.0f;
}

void atualizarNivelTanque(float mvValor, float &porcentoOut, float &litrosOut) {
  if (mvValor <= tabelaMvBoia[0]) {
    litrosOut = tabelaLitrosBoia[0];
  } else if (mvValor >= tabelaMvBoia[NUM_PONTOS_BOIA - 1]) {
    litrosOut = tabelaLitrosBoia[NUM_PONTOS_BOIA - 1];
  } else {
    litrosOut = 0.0f;
    for (int i = 0; i < NUM_PONTOS_BOIA - 1; i++) {
      if (mvValor >= tabelaMvBoia[i] && mvValor <= tabelaMvBoia[i + 1]) {
        float fator = (mvValor - tabelaMvBoia[i]) / (tabelaMvBoia[i + 1] - tabelaMvBoia[i]);
        litrosOut = tabelaLitrosBoia[i] + fator * (tabelaLitrosBoia[i + 1] - tabelaLitrosBoia[i]);
        break;
      }
    }
  }

  litrosOut = constrain(litrosOut, 0.0f, CAPACIDADE_TANQUE_LITROS);
  porcentoOut = constrain((litrosOut / CAPACIDADE_TANQUE_LITROS) * 100.0f, 0.0f, 100.0f);
}

// --- COMANDOS RECEBIDOS DO REACT NATIVE ---
void processarComandoBluetooth(String comando) {
  comando.trim();

  if (comando.indexOf("RESET_TRIP_A") >= 0) {
    if (xSemaphoreTake(mutexDados, pdMS_TO_TICKS(100)) == pdTRUE) {
      tripA.distanciaMetros = 0.0;
      tripA.litrosConsumidos = 0.0;
      tripA.tempoSegundos = 0;
      memoria.putFloat("distA", 0.0);
      memoria.putFloat("litrosA", 0.0);
      memoria.putULong("tempoA", 0);
      xSemaphoreGive(mutexDados);
      Serial.println("[CMD BT] -> TRIP A Resetada!");
    }
  }
  else if (comando.indexOf("RESET_TRIP_B") >= 0) {
    if (xSemaphoreTake(mutexDados, pdMS_TO_TICKS(100)) == pdTRUE) {
      tripB.distanciaMetros = 0.0;
      tripB.litrosConsumidos = 0.0;
      tripB.tempoSegundos = 0;
      memoria.putFloat("distB", 0.0);
      memoria.putFloat("litrosB", 0.0);
      memoria.putULong("tempoB", 0);
      xSemaphoreGive(mutexDados);
      Serial.println("[CMD BT] -> TRIP B Resetada!");
    }
  }
  // [NOVO] Reset independente para a Trip Total
  else if (comando.indexOf("RESET_TRIP_TOTAL") >= 0) {
    if (xSemaphoreTake(mutexDados, pdMS_TO_TICKS(100)) == pdTRUE) {
      tripTotal.distanciaMetros = 0.0;
      tripTotal.litrosConsumidos = 0.0;
      tripTotal.tempoSegundos = 0;
      memoria.putFloat("distTot", 0.0);
      memoria.putFloat("litrosTot", 0.0);
      memoria.putULong("tempoTot", 0);
      xSemaphoreGive(mutexDados);
      Serial.println("[CMD BT] -> TRIP TOTAL Resetada!");
    }
  }
}

void btCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
  if (event == ESP_SPP_SRV_OPEN_EVT) {
    bluetoothConectado = true;
    Serial.println("[BT EVENT] CONECTADO!");
  } else if (event == ESP_SPP_CLOSE_EVT) {
    bluetoothConectado = false;
    Serial.println("[BT EVENT] DESCONECTADO!");
  }
}

// --- TAREFA DEDICADA DO BLUETOOTH (Core 0) ---
void TaskBluetooth(void *pvParameters) {
  for (;;) {
    if (SerialBT.available()) {
      String comandoRecebido = SerialBT.readStringUntil('\n');
      processarComandoBluetooth(comandoRecebido);
    }

    if (millis() - tempoUltimoEnvioBT >= INTERVALO_ENVIO_BT) {
      tempoUltimoEnvioBT = millis();

      if (SerialBT.hasClient()) {
        float velSnap = 0.0;
        float consSnap = 0.0;
        const char* unidSnap = "L/h";
        bool cutSnap = false;

        float porcSnap = 0.0;
        float restSnap = 0.0;
        float autSnap = 0.0;

        DadosTrip tripASnap;
        DadosTrip tripBSnap;
        DadosTrip tripTotalSnap; // [NOVO]

        if (xSemaphoreTake(mutexDados, pdMS_TO_TICKS(50)) == pdTRUE) {
          velSnap = velocidadeKmH;
          consSnap = consumoCalculado;
          unidSnap = unidadeConsumo;
          cutSnap = emCutOff;

          porcSnap = nivelTanquePorcento;
          restSnap = litrosRestantesTanque;
          autSnap = autonomiaEstimadaKm;

          tripASnap = tripA;
          tripBSnap = tripB;
          tripTotalSnap = tripTotal; // [NOVO]
          xSemaphoreGive(mutexDados);
        }

        // [ALTERADO] Aumentado de 500 para 640 bytes para comportar trip_total
        StaticJsonDocument<640> doc;

        JsonObject inst = doc.createNestedObject("instantaneo");
        inst["velocidade"] = velSnap;
        inst["consumo"] = consSnap;
        inst["unidade"] = unidSnap;
        inst["cutoff"] = cutSnap;

        JsonObject tanque = doc.createNestedObject("tanque");
        tanque["porcentagem"] = porcSnap;
        tanque["litros_restantes"] = restSnap;
        tanque["autonomia_km"] = autSnap;

        JsonObject tA = doc.createNestedObject("trip_a");
        tA["km"] = tripASnap.distanciaMetros / 1000.0;
        tA["litros"] = tripASnap.litrosConsumidos;
        tA["media_kml"] = (tripASnap.litrosConsumidos > 0) ? ((tripASnap.distanciaMetros / 1000.0) / tripASnap.litrosConsumidos) : 0.0;
        tA["tempo_min"] = tripASnap.tempoSegundos / 60;

        JsonObject tB = doc.createNestedObject("trip_b");
        tB["km"] = tripBSnap.distanciaMetros / 1000.0;
        tB["litros"] = tripBSnap.litrosConsumidos;
        tB["media_kml"] = (tripBSnap.litrosConsumidos > 0) ? ((tripBSnap.distanciaMetros / 1000.0) / tripBSnap.litrosConsumidos) : 0.0;
        tB["tempo_min"] = tripBSnap.tempoSegundos / 60;

        // [NOVO] Bloco trip_total no JSON
        JsonObject tTot = doc.createNestedObject("trip_total");
        tTot["km"] = tripTotalSnap.distanciaMetros / 1000.0;
        tTot["litros"] = tripTotalSnap.litrosConsumidos;
        tTot["media_kml"] = (tripTotalSnap.litrosConsumidos > 0) ? ((tripTotalSnap.distanciaMetros / 1000.0) / tripTotalSnap.litrosConsumidos) : 0.0;
        tTot["tempo_min"] = tripTotalSnap.tempoSegundos / 60;

        String jsonSaida;
        serializeJson(doc, jsonSaida);
        SerialBT.println(jsonSaida);
      }
    }
    vTaskDelay(50 / portTICK_PERIOD_MS);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  mutexDados = xSemaphoreCreateMutex();

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  SerialBT.register_callback(btCallback);
  SerialBT.begin("Astra_Trip_Computer");

  pinMode(PINO_BICO, INPUT_PULLUP);
  pinMode(PINO_VSS, INPUT_PULLUP);
  pinMode(PINO_BOIA, INPUT);
  pinMode(PINO_POS_CHAVE, INPUT_PULLUP);

  mvBoiaFiltrado = lerMvBoia();
  float porcInicial = 0.0;
  float litrosIniciais = 0.0;
  atualizarNivelTanque(mvBoiaFiltrado, porcInicial, litrosIniciais);

  memoria.begin("viagem", false);
  if (xSemaphoreTake(mutexDados, pdMS_TO_TICKS(100)) == pdTRUE) {
    nivelTanquePorcento = porcInicial;
    litrosRestantesTanque = litrosIniciais;

    tripA.distanciaMetros      = memoria.getFloat("distA", 0.0);
    tripA.litrosConsumidos     = memoria.getFloat("litrosA", 0.0);
    tripA.tempoSegundos        = memoria.getULong("tempoA", 0);

    tripB.distanciaMetros      = memoria.getFloat("distB", 0.0);
    tripB.litrosConsumidos     = memoria.getFloat("litrosB", 0.0);
    tripB.tempoSegundos        = memoria.getULong("tempoB", 0);

    // [NOVO] Recupera Trip Total da Flash
    tripTotal.distanciaMetros  = memoria.getFloat("distTot", 0.0);
    tripTotal.litrosConsumidos = memoria.getFloat("litrosTot", 0.0);
    tripTotal.tempoSegundos    = memoria.getULong("tempoTot", 0);

    xSemaphoreGive(mutexDados);
  }
  Serial.println("[MEMÓRIA] Dados carregados!");

  attachInterrupt(digitalPinToInterrupt(PINO_BICO), interpBico, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PINO_VSS), interpVSS, RISING);

  xTaskCreatePinnedToCore(TaskBluetooth, "TaskBT", 4096, NULL, 1, NULL, 0);
}

void loop() {
  static unsigned long tempoUltimaMatematica = 0;

  // GATILHO DE SALVAMENTO DE ENERGIA (PÓS-CHAVE COM DEBOUNCE)
  int estadoChave = digitalRead(PINO_POS_CHAVE);
  unsigned long agoraMillis = millis();

  if (estadoChave == HIGH) {
    if (!dadosSalvos) {
      if (!aguardandoEstabilizarDesligado) {
        aguardandoEstabilizarDesligado = true;
        inicioChaveDesligada = agoraMillis;
      } else if ((agoraMillis - inicioChaveDesligada) >= DEBOUNCE_POS_CHAVE_MS) {
        Serial.println("[SISTEMA] Chave desligada (estável). Gravando dados na flash...");
        if (xSemaphoreTake(mutexDados, pdMS_TO_TICKS(200)) == pdTRUE) {
          memoria.putFloat("distA", tripA.distanciaMetros);
          memoria.putFloat("litrosA", tripA.litrosConsumidos);
          memoria.putULong("tempoA", tripA.tempoSegundos);

          memoria.putFloat("distB", tripB.distanciaMetros);
          memoria.putFloat("litrosB", tripB.litrosConsumidos);
          memoria.putULong("tempoB", tripB.tempoSegundos);

          // [NOVO] Salva Trip Total na Flash
          memoria.putFloat("distTot", tripTotal.distanciaMetros);
          memoria.putFloat("litrosTot", tripTotal.litrosConsumidos);
          memoria.putULong("tempoTot", tripTotal.tempoSegundos);

          xSemaphoreGive(mutexDados);
        }

        dadosSalvos = true;
        aguardandoEstabilizarDesligado = false;
        Serial.println("[MEMÓRIA] Gravação concluída!");
      }
    }
  } else {
    aguardandoEstabilizarDesligado = false;
    if (dadosSalvos) {
      dadosSalvos = false;
    }
  }

  // MATEMÁTICA DE 1 SEGUNDO
  if (agoraMillis - tempoUltimaMatematica >= 1000) {
    tempoUltimaMatematica = agoraMillis;

    float mvAtual = lerMvBoia();
    mvBoiaFiltrado = (ALFA_FILTRO_BOIA * mvAtual) + ((1.0f - ALFA_FILTRO_BOIA) * mvBoiaFiltrado);

    float nivelLocal = 0.0;
    float litrosRestantesLocal = 0.0;
    atualizarNivelTanque(mvBoiaFiltrado, nivelLocal, litrosRestantesLocal);

    noInterrupts();
    unsigned long pulsosNaJanela = contadorPulsosVSS;
    contadorPulsosVSS = 0;
    unsigned long microsBruto = tempoTotalInjecaoMicros;
    tempoTotalInjecaoMicros = 0;
    interrupts();

    float metrosNoSegundo = pulsosNaJanela / PULSOS_VSS_POR_METRO;
    float velLocal = metrosNoSegundo * 3.6;

    float litrosBrutosNoSegundo = microsParaLitros((float)microsBruto);
    float microsSuavizado = calcularMediaBico((float)microsBruto);
    float litrosSuavizadosNoSegundo = microsParaLitros(microsSuavizado);

    bool cutOffLocal = (velLocal > 5.0 && microsBruto == 0);
    const char* unidLocal = "L/h";
    float consLocal = 0.0;

    if (velLocal <= 10.0) {
      unidLocal = "L/h";
      consLocal = litrosSuavizadosNoSegundo * 3600.0;
    } else {
      unidLocal = "km/L";
      if (litrosSuavizadosNoSegundo > 0) {
        float kmPercorridosNoSegundo = velLocal / 3600.0;
        consLocal = kmPercorridosNoSegundo / litrosSuavizadosNoSegundo;
      } else {
        consLocal = 0.0;
      }
    }

    float distTripAKmLog = 0.0;
    float litrosTripALog = 0.0;
    float distTripTotKmLog = 0.0;
    float litrosTripTotLog = 0.0;

    if (xSemaphoreTake(mutexDados, pdMS_TO_TICKS(50)) == pdTRUE) {
      velocidadeKmH = velLocal;
      consumoCalculado = consLocal;
      unidadeConsumo = unidLocal;
      emCutOff = cutOffLocal;
      nivelTanquePorcento = nivelLocal;
      litrosRestantesTanque = litrosRestantesLocal;

      if (!dadosSalvos && (velLocal > 0 || litrosBrutosNoSegundo > 0)) {
        tripA.distanciaMetros += metrosNoSegundo;
        tripA.litrosConsumidos += litrosBrutosNoSegundo;
        tripA.tempoSegundos++;

        tripB.distanciaMetros += metrosNoSegundo;
        tripB.litrosConsumidos += litrosBrutosNoSegundo;
        tripB.tempoSegundos++;

        // [NOVO] Acumula também na Trip Total
        tripTotal.distanciaMetros += metrosNoSegundo;
        tripTotal.litrosConsumidos += litrosBrutosNoSegundo;
        tripTotal.tempoSegundos++;
      }

      // [ALTERADO] Usa tripTotal como referência principal de autonomia (cai para tripA ou 10.0 se zerada)
      float mediaParaAutonomia = 10.0;
      if (tripTotal.litrosConsumidos > 0.1) {
        mediaParaAutonomia = (tripTotal.distanciaMetros / 1000.0) / tripTotal.litrosConsumidos;
      } else if (tripA.litrosConsumidos > 0.1) {
        mediaParaAutonomia = (tripA.distanciaMetros / 1000.0) / tripA.litrosConsumidos;
      }
      autonomiaEstimadaKm = litrosRestantesTanque * mediaParaAutonomia;

      distTripAKmLog = tripA.distanciaMetros / 1000.0;
      litrosTripALog = tripA.litrosConsumidos;
      distTripTotKmLog = tripTotal.distanciaMetros / 1000.0;
      litrosTripTotLog = tripTotal.litrosConsumidos;

      xSemaphoreGive(mutexDados);
    }

    // --- LOG DE MÁQUINA VIA SERIAL ---
    Serial.printf("[LOG] Vel: %0.1f km/h | Inst: %0.2f %s | Trip A: %0.2f km / %0.3f L | Total: %0.2f km / %0.3f L | Tanque: %0.1f L (%.0f mV) | Salvo: %s\n",
                  velLocal,
                  consLocal,
                  unidLocal,
                  distTripAKmLog,
                  litrosTripALog,
                  distTripTotKmLog,
                  litrosTripTotLog,
                  litrosRestantesLocal,
                  mvBoiaFiltrado,
                  dadosSalvos ? "SIM" : "NAO");
  }
}