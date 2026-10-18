# Połączenia sprzętowe: lista przewód po przewodzie

Źródła: strony produktowe Matek (F405-Wing, M10Q-5883, ASPD-4525), strona ArduPilota o płytce, `hwdef.dat`.
Opis padów FC pochodzi ze strony **F405-Wing** (nie V2): przed lutowaniem porównaj z nadrukiem na swojej płytce
i z instrukcją V2. Kolumna „Źródło” mówi, skąd wzięto dany wiersz.

Oznaczenia padów FC: `VBAT`, `GND`, `5V`, `Vx` (BEC serw), `DA1/CL1`, `DA2/CL2` (I²C = SDA/SCL), `R1/T1` … `R6/T6` (UART),
`M1`, `M2`, `S3` … `S8` (wyjścia), `S9`, `LED`, `BUZ`. **Wszystkie masy (GND) są wspólne.**

## 1. Zasilanie

| # | Od | Do | Uwagi | Źródło |
|---|---|---|---|---|
| Z1 | Akumulator 3S, **+** | FC `VBAT` (wejście PDB, 9–30 V) | przekrój i złącze dobierz do prądu szczytowego, patrz sekcja 7 | Matek |
| Z2 | Akumulator 3S, **−** | FC `GND` | | Matek |
| Z3 | FC pad zasilania ESC nr 1 (**+**/**−**) | ESC #1 i ESC #2 (lewa para), dwa przewody na jeden pad | cały prąd silników płynie przez czujnik płytki: patrz sekcja 7 | Matek, decyzja |
| Z4 | FC pad zasilania ESC nr 2 (**+**/**−**) | ESC #3 i ESC #4 (prawa para), dwa przewody na jeden pad | j.w. | Matek, decyzja |
| Z5 | FC `5V` (BEC 5 V, 2 A ciągłe) | GPS M10Q-5883 `5V`, pitot ASPD-4525 `5V`, odbiornik RP1 V2 `5V` | pady `5V` dostają zasilanie tylko z akumulatora, nie z USB | ArduPilot, Matek |
| Z6 | FC `Vx` (BEC serw, 5 A ciągłe) | zasilanie obu serw JX PDI-6221MG (przewód czerwony) | serwa na **5 V**, czyli domyślne ustawienie `Vx`: zworek 6 V / 7,2 V nie ruszać | Matek, decyzja |
| Z7 | ESC #1–#4, kabel sygnałowy | tylko sygnał + masa do FC | Jupiter 35A nie ma BEC (wg sklepu), więc nie ma czerwonego przewodu 5 V do odłączania; jeśli jest, nie podłączaj go | sklep, dobra praktyka |

## 2. Sygnały

### 2.1 Czujniki i odbiornik

| # | Od (urządzenie · pin) | Do (FC · pad) | Sygnał | Parametry w baseline | Źródło |
|---|---|---|---|---|---|
| S1 | M10Q-5883 `TX` | `R3` | UART3 RX FC | `SERIAL3_PROTOCOL=5`, `SERIAL3_BAUD=115` | Matek |
| S2 | M10Q-5883 `RX` | `T3` | UART3 TX FC | `GPS1_TYPE=1` (auto) | Matek |
| S3 | M10Q-5883 `DA` | `DA2` | I²C SDA, kompas QMC5883L | kompas wykrywa się sam, `COMPASS_ORIENT=0` | Matek |
| S4 | M10Q-5883 `CL` | `CL2` | I²C SCL, kompas QMC5883L | | Matek |
| S5 | ASPD-4525 `SDA` | `DA2` | I²C SDA, pitot MS4525 | `ARSPD_TYPE=1`, `ARSPD_USE=1` | Matek |
| S6 | ASPD-4525 `SCL` | `CL2` | I²C SCL, pitot MS4525 | domyślnie `ARSPD_BUS=1` (czyli I2C2) | Matek, ArduPilot |
| S7 | RP1 V2 `TX` | `R1` | odbiornik → FC (CRSF albo MAVLink) | zależnie od profilu: `SERIAL1_PROTOCOL=23` (pilot) lub `=2` (laptop) | ELRS |
| S8 | RP1 V2 `RX` | `T1` | FC → odbiornik (telemetria) | | ELRS |

Złącza producenta: M10Q-5883 ma JST-GH-6P (`5V`, `RX`, `TX`, `CL`, `DA`, `G`), ASPD-4525 ma JST-GH-4P (`5V`, `SCL`, `SDA`, `GND`).
Kompas i pitot dzielą jedną magistralę I2C2, więc potrzebny jest rozgałęźnik albo wspólny punkt lutowniczy.
Odbiornik jest na UART1, bo ma DMA na odbiorze: tryb MAVLink w ELRS pracuje z prędkością 460800 i ELRS zaleca port z DMA.
To samo okablowanie służy obu trybom sterowania (`docs/control-modes.md`).

Adresy na magistrali: kompas QMC5883L `0x0D`, pitot MS4525 `0x28`, barometr na płytce `0x76` (na I2C1). Żadne się nie kolidują.

### 2.2 Wyjścia: regulatory i serwa

| # | Od (FC · pad) | Do | Sygnał | Parametry w baseline | Źródło |
|---|---|---|---|---|---|
| O1 | `M1` (wyjście 1) + `GND` | ESC #1, kabel sygnałowy | DShot300 | `SERVO1_FUNCTION=73` (ThrottleLeft) | założenie |
| O2 | `M2` (wyjście 2) + `GND` | ESC #2 | DShot300 | `SERVO2_FUNCTION=73` (ThrottleLeft) | założenie |
| O3 | `S3` (wyjście 3) + `GND` | ESC #3 | DShot300 | `SERVO3_FUNCTION=74` (ThrottleRight) | założenie |
| O4 | `S4` (wyjście 4) + `GND` | ESC #4 | DShot300 | `SERVO4_FUNCTION=74` (ThrottleRight) | założenie |
| O5 | `S5` (wyjście 5) | serwo JX #1, przewód sygnałowy (żółty/biały) | PWM, oś pitch | `SERVO5_FUNCTION=19` (Elevator) | założenie |
| O6 | `S6` (wyjście 6) | serwo JX #2, przewód sygnałowy | PWM, oś yaw | `SERVO6_FUNCTION=21` (Rudder) | założenie |

Dla wszystkich: `SERVO_BLH_MASK=15` (wyjścia 1–4) i `SERVO_BLH_OTYPE=5` (DShot300). Wyjścia 1–2, 3–4 i 5–6 to osobne grupy timerów:
silniki (DShot) i serwa (PWM) się nie wykluczają. Masa serw: z szyny serw, wspólna z `GND` FC.

### 2.3 Pomiar baterii (na płytce, bez przewodów)

`BATT_MONITOR=4`, `BATT_VOLT_PIN=10`, `BATT_CURR_PIN=11`, `BATT_VOLT_MULT=11`, `BATT_AMP_PERVLT=31.7`. Wartości zgodne ze specyfikacją Matek
(dzielnik napięcia 1:10, czujnik prądu skala 317, czyli 31.7 A/V).

## 3. Regulator → silnik (3 fazy)

| # | Od | Do | Rola | Uwagi |
|---|---|---|---|---|
| M1 | ESC #1 (3 przewody fazowe) | A2212 #1 | lewa strona, ciągnący (przód) | |
| M2 | ESC #2 | A2212 #2 | lewa strona, pchający (tył) | |
| M3 | ESC #3 | A2212 #3 | prawa strona, ciągnący (przód) | |
| M4 | ESC #4 | A2212 #4 | prawa strona, pchający (tył) | |

Przyporządkowanie przód/tył do wyjść jest przykładowe, ale każdy silnik musi dawać **ciąg do przodu**. Kierunek obrotu zmienia się
zamianą dowolnych dwóch faz albo bez lutowania: bit danego wyjścia w `SERVO_BLH_RVMASK` (komenda DShot do AM32, np. 2 = wyjście 2). Pchający silnik potrzebuje śmigła o odpowiednim kierunku (pusher).

## 4. Połączenia mechaniczne

| # | Od | Do | Uwagi |
|---|---|---|---|
| K1 | serwo JX #1 (z O5) | oś pitch ogona | ogranicz mechanicznie wychylenie, serwo ma 180° |
| K2 | serwo JX #2 (z O6) | oś yaw ogona | j.w. |

## 5. Piny wolne

`R4/T4` (UART4, domyślnie GPS2), `R5/T5` (UART5), `R6/T6` (UART6, w baseline wyłączony), `R2`/`SBUS` (wejście RC SBUS/PPM, w baseline nieużywane, bo odbiornik jest na UART1),
`S7`, `S8`, `S9` (pad), `LED` (wyjście 10), `BUZ` (buzzer), pad RSSI, `DA1/CL1` (I²C1 z barometrem na płytce), `3V3` (BEC 3,3 V, 500 mA).

## 6. Ostatnia kontrola przed pierwszym zasileniem

- [ ] Polaryzacja akumulatora i padów ESC sprawdzona omomierzem/multimetrem, zwarcia `VBAT`–`GND` brak.
- [ ] Zworka `Vx` w pozycji domyślnej (5 V), zmierz napięcie na szynie serw przed podłączeniem serw.
- [ ] Silniki **bez śmigieł**.
- [ ] Wszystkie masy wspólne, żaden czerwony przewód BEC z ESC nie trafia do FC.
- [ ] GPS/kompas strzałką do przodu (w ArduPilocie rotacja kompasu „None”, przy strzałce FC też do przodu).

## 7. Uwagi i ryzyka

- **Prąd przez płytkę.** Wszystkie 4 ESC są zasilane z padów płytki, więc cały prąd silników płynie przez jej czujnik, który ma wg Matek
  **60 A ciągłe, 104 A szczyt**. Cztery silniki A2212 z regulatorami po 35 A mogą w sumie przekroczyć 60 A (zależy od śmigieł).
  Zmierz pobór wattomierzem przy pełnym gazie wszystkich silników i dobierz śmigła tak, żeby suma była poniżej 60 A,
  a `THR_MAX` ewentualnie ogranicz. Plus: odczyt prądu i mAh z FC obejmuje cały napęd.
- **Kompas blisko mocy.** Producent zaleca ≥10 cm od przewodów zasilających, ESC, silników i żelaza. Przy czterech silnikach i dużych prądach montuj moduł GPS daleko od okablowania mocy.
- **BEC serw.** `Vx` daje do 5 A ciągłych przy 5 V. Prąd chwilowy dwóch JX-ów 20 kg pod obciążeniem sprawdź w karcie producenta.
- **I²C.** Dwa urządzenia na jednej magistrali: jeśli pitot się nie wykrywa, ustaw `ARSPD_BUS=0`. Przewody I²C trzymaj krótkie i z dala od przewodów mocy.
- **Zasilanie z USB.** Pady `5V` nie dostają zasilania z USB, więc GPS, pitot i odbiornik działają dopiero po podłączeniu akumulatora (z ArduPilota).
