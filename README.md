# 🚗 Astra Computer Board — ESP32 + React Native
![License](https://img.shields.io/badge/license-MIT-blue.svg)
![ESP32](https://img.shields.io/badge/Hardware-ESP32-green.svg)
![Bluetooth](https://img.shields.io/badge/Bluetooth-Classic%20(SPP)-0082fc.svg)

Uma solução open-source para criação de um **Computador de Bordo Inteligente** aplicado ao Chevrolet Astra 2.0 8V (com suporte adaptável a outros veículos injetados). 

O projeto consiste no firmware embarcado para **ESP32** (desenvolvido em C++/Arduino Framework) que realiza a leitura de sensores do veículo em tempo real via interrupções de hardware e ADC, processa métricas de consumo/velocidade/autonomia e transmite os dados via **Bluetooth Classic (SPP)** em formato JSON para um **Aplicativo Mobile em React Native**.
https://github.com/luksabri/Astra-Trip-Computer-React-Native-ESP32-

---

## 📌 Funcionalidades Principais

* **Velocidade em Tempo Real:** Leitura de pulsos do sensor VSS (*Vehicle Speed Sensor*).
* **Consumo Instantâneo:** Medição da largura de pulso da injeção eletrônica com suavização por média móvel.
  * Alternância automática de unidades: **L/h** (veículo parado/baixa velocidade) ou **km/L** (veículo em movimento).
* **Detecção de Cut-Off:** Identifica quando a ECU corta a injeção em desacelerações engrenadas acima de 5 km/h.
* **Nível de Tanque e Autonomia:** Leitura analógica da bóia de combustível (0-25V) com estimativa dinâmica de autonomia restante.
* **Múltiplos Odômetros Parciais (Trip A / Trip B):** Acumuladores independentes para distância, litros consumidos, tempo rodado e média de consumo ($\text{km/L}$).
* **Comunicação Bluetooth Bidirecional:**
  * Envio contínuo de dados via JSON estruturado para o aplicativo móvel.
  * Recepção de comandos remotos vindo do app (ex: `RESET_TRIP_A`, `RESET_TRIP_B`).
* **Arquitetura Multithread (FreeRTOS):** A tarefa de comunicação Bluetooth é processada em um núcleo dedicado (`Core 0`), mantendo o loop principal e as interrupções de hardware livres de travamentos no `Core 1`.

---

## 🏗️ Arquitetura do Sistema

```text
       [ Sensores do Veículo ]
     ( Bico Injetor | VSS | Bóia | POS CHAVE )
                  │
                  ▼
          [ Optocopladores ]
                  │
                  ▼
            ┌──────────┐
            │  ESP32   │  ── FreeRTOS (Core 0: BT / Core 1: Leitura)
            └──────────┘
                  │
          Bluetooth SPP (JSON)
                  │
                  ▼
    ┌──────────────────────────┐
    │  App Mobile React Native │  ── Exibição de Telemetria e Comandos
    └──────────────────────────┘
```
## ⚙️ Parâmetros de Calibração (Firmware)
**Se você estiver aplicando este projeto em outro veículo com especificações diferentes, ajuste as seguintes constantes no arquivo C++ do ESP32:**

```cpp
const int NUMERO_BICOS = 4;                 // Número de cilindros/bicos
const float VAZAO_BICO_ML_MS = 0.0035;      // Vazão individual (mL/ms)
const float PULSOS_VSS_POR_METRO = 16,95;     // Razão de pulsos/metro do VSS
const float CAPACIDADE_TANQUE_LITROS = 52.0;// Capacidade máxima do tanque
```

---

## 🧪 Testes de Bancada com ESP32 (Simulador)

# Astra Computer Board — ESP32 & React Native (`AstraDashboard`)

Computador de bordo embarcado com **ESP32** (`BluetoothSerial` SPP como `Astra_Trip_Computer`) e aplicativo **AstraDashboard** (React Native / `react-native-bluetooth-classic`) desenvolvido para o **Chevrolet Astra 2.0 8V Flex** (tanque de **52 L**).

> **Escopo:** Esta documentação cobre o firmware principal (`esp32-astra-1.0`), os modos de simulação em bancada (na mesma placa via `MODO_SIMULACAO` e com segundo ESP32) e a integração com o app React Native (`AstraDashboard`). Arquivos legados (`esp32_filtros_vss` e `A_e_B`) não fazem parte deste fluxo.

---

## 1. Visão Geral do Sistema

* **Aquisição em tempo real (ESP32):** Lê pulsos do bico injetor, pulsos do sensor de velocidade (VSS), tensão em mV do módulo da bóia de combustível e estado do pós-chave (`12 V`) por meio de optoacopladores e módulo analógico.
* **Cálculo e acumulação:** Calcula velocidade (`km/h`), consumo instantâneo (`L/h` até `10 km/h` e `km/L` acima de `10 km/h`), condição de **cut-off** e acumuladores independentes de **Trip A**, **Trip B** e **Trip Total** (distância, litros consumidos e tempo de motor).
* **Persistência na Flash (`Preferences`):** Salva os acumuladores das trips na memória não-volátil ao detectar o desligamento estável do pós-chave e permite reset individual via comandos Bluetooth.
* **Telemetria via Bluetooth Classic (SPP):** Envia o estado em formato JSON a cada `1000 ms` para o aplicativo **AstraDashboard**.

---

## 2. Pinagem e Constantes do Firmware (`esp32-astra-1.0`)

### Mapeamento de Pinos (ESP32)

| Sinal / Função | Pino ESP32 | Modo / Interrupção | Detalhes de Operação |
| :--- | :--- | :--- | :--- |
| **Bico Injetor** | `GPIO 33` (`PINO_BICO`) | `INPUT_PULLUP`, interrupção `CHANGE` (`interpBico`) | Pulso ativo em nível `LOW` via optoacoplador |
| **Velocidade (VSS)** | `GPIO 27` (`PINO_VSS`) | `INPUT_PULLUP`, interrupção `RISING` (`interpVSS`) | Debounce de `500 µs` entre pulsos |
| **Bóia de Combustível** | `GPIO 32` (`PINO_BOIA`) | `INPUT` (`analogReadMilliVolts`, `ADC_11db`) | Média de 16 leituras + filtro EMA (`ALFA_FILTRO_BOIA = 0.05`) |
| **Pós-Chave (12 V)** | `GPIO 25` (`PINO_POS_CHAVE`) | `INPUT_PULLUP` | `HIGH` indica chave desligada; debounce de `500 ms` para gravar na Flash |

### Parâmetros de Calibração e Tanque

* `NUMERO_BICOS`: `4`
* `VAZAO_BICO_ML_MS`: `0.0035` mL/ms
* `PULSOS_VSS_POR_METRO`: `16.95`
* `CAPACIDADE_TANQUE_LITROS`: `52.0` L
* **Tabela multi-pontos da bóia (`mV` → `Litros`):**
  * `405.0 mV` → `52.0 L` (1/1 Cheio)
  * `610.0 mV` → `39.0 L` (3/4)
  * `900.0 mV` → `26.0 L` (1/2)
  * `1220.0 mV` → `13.0 L` (1/4)
  * `1395.0 mV` → `6.0 L` (Início da reserva)
  * `1480.0 mV` → `0.0 L` (Vazio)

---

## 3. Arquitetura em Dois Núcleos (FreeRTOS)

O firmware separa a matemática/persistência e a comunicação Bluetooth usando `mutexDados` (`SemaphoreHandle_t`) para proteger variáveis compartilhadas:

* **Core 1 (`loop()`):**
  * **Gravação no desligamento do pós-chave:** Quando `PINO_POS_CHAVE` permanece em `HIGH` por `DEBOUNCE_POS_CHAVE_MS` (`500 ms`), salva `distA`, `litrosA`, `tempoA`, `distB`, `litrosB`, `tempoB`, `distTot`, `litrosTot` e `tempoTot` na namespace `"viagem"` (`Preferences`), marcando `dadosSalvos = true` até o próximo ciclo com chave ligada (`LOW`).
  * **Ciclo de `1000 ms`:** Lê e filtra o nível do tanque, calcula velocidade e consumo instantâneo com média móvel de 3 amostras (`TAMANHO_AMOSTRAS = 3`), detecta **cut-off** (`velLocal > 5.0 && microsBruto == 0`) e acumula `tripA`, `tripB` e `tripTotal` a partir de `litrosBrutosNoSegundo` quando `!dadosSalvos && (velLocal > 0 || litrosBrutosNoSegundo > 0)`.
  * **Autonomia estimada:** Calcula `litrosRestantesTanque * mediaParaAutonomia`, priorizando a média da `tripTotal` (`litrosConsumidos > 0.1`), caindo para `tripA` ou `10.0 km/L` padrão.
* **Core 0 (`TaskBluetooth`, stack `4096` bytes):**
  * Escuta comandos encerrados em `\n` via `SerialBT` e processa `RESET_TRIP_A`, `RESET_TRIP_B` e `RESET_TRIP_TOTAL` (zerando RAM e Flash).
  * A cada `1000 ms`, com cliente Bluetooth conectado (`SerialBT.hasClient()`), monta e envia o JSON via `SerialBT.println(jsonSaida)`.

> **Recomendação de ajuste no `TaskBluetooth`:** Use `StaticJsonDocument<1024>` (com verificação `doc.overflowed()`) e `tempoSegundos / 60.0` para evitar aperto no buffer JSON de `trip_total` e preservar frações de minuto em viagens curtas.

---

## 4. Testes em Bancada

### A. Simulação na Mesma Placa ESP32 (`MODO_SIMULACAO`)

Permite testar leitura de pulsos e acumulação das trips na própria placa ESP32 configurando `#define MODO_SIMULACAO true` e chamando `simularSinaisBancada()` no `loop()`:

* `GND` ↔ `GND` (terra comum)
* `GPIO 18` (`PINO_SIM_BICO`) → `GPIO 33` (`PINO_BICO`) — pulso `LOW` de `6.3 ms` a cada `48 ms`
* `GPIO 19` (`PINO_SIM_VSS`) → `GPIO 27` (`PINO_VSS`) — alternância a cada `1327 µs` (~80 km/h)
* `GND` → `GPIO 25` (`PINO_POS_CHAVE`) — simula pós-chave ligado para acumular os dados das trips

> **Antes de instalar no carro:** Altere `#define MODO_SIMULACAO false` e remova os jumpers dos pinos de simulação.

### B. Simulação com Segundo ESP32 (Gerador de Sinais via DAC e Pulsos)

Um segundo ESP32 gera sinais de velocidade, bico injetor (`LOW` ativo) e nível de tanque via DAC (`dacWrite` em `GPIO 25`), com ciclo automático de 7 fases e comandos via Monitor Serial (`115200` baud):

* `GND` ↔ `GND` (terra comum)
* `GPIO 19` (`PINO_SIM_BICO`) → `GPIO 33` (`PINO_BICO`)
* `GPIO 26` (`PINO_SIM_VSS`) → `GPIO 27` (`PINO_VSS`)
* `GPIO 25` (`PINO_SIM_BOIA`, DAC1) → `GPIO 32` (`PINO_BOIA`)

Comandos disponíveis no Monitor Serial do simulador: `vel <valor>`, `consumo <valor>`, `tanque <0-100>`, `cutoff`, `lenta`, `auto`, `status` e `ajuda`.

---

## 5. Protocolo Bluetooth (JSON e Comandos)

### Payload JSON Enviado a Cada `1000 ms`

```json
{
  "instantaneo": {
    "velocidade": 80.0,
    "consumo": 13.5,
    "unidade": "km/L",
    "cutoff": false
  },
  "tanque": {
    "porcentagem": 75.0,
    "litros_restantes": 39.0,
    "autonomia_km": 450.0
  },
  "trip_a": {
    "km": 12.4,
    "litros": 1.1,
    "media_kml": 11.2,
    "tempo_min": 15.0
  },
  "trip_b": {
    "km": 120.0,
    "litros": 9.5,
    "media_kml": 12.6,
    "tempo_min": 95.0
  },
  "trip_total": {
    "km": 340.0,
    "litros": 28.0,
    "media_kml": 12.1,
    "tempo_min": 290.0
  }
}