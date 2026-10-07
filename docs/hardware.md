# Sprzęt

Źródła: strona ArduPilota o płytce (ardupilot.org, „Mateksys F405-Wing”), upstream
`libraries/AP_HAL_ChibiOS/hwdef/MatekF405-Wing/hwdef.dat` oraz `features.txt` buildu 4.7.1.
Upstream ma jeden target `MatekF405-Wing` dla obu rewizji płytki; IMU i barometr są wykrywane automatycznie.
Instrukcji Mateksys dla wersji V2 nie czytałem – napięcia BEC i pinout sprawdź w niej samodzielnie.

## Lista części i podłączenie

| Część | Rola | Podłączenie |
|---|---|---|
| Matek F405-Wing V2 | kontroler lotu | zasilanie 9–30 V; pakiet 3S (progi baterii w baseline: 10,5 V ostrzeżenie, 9,9 V krytyczne) |
| Matek M10Q-5883 | GPS (u-blox M10) + kompas QMC5883L | TX/RX → R3/T3 (`SERIAL3`); SDA/SCL → port I2C; 5 V i GND z płytki |
| Matek ASPD-4525 | pitot, czujnik MS4525 | SDA/SCL → ten sam port I2C co kompas (adresy się nie kolidują, potrzebny rozgałęźnik) |
| RadioMaster RP1 V2 ELRS 2.4 GHz | odbiornik CRSF | TX odbiornika → R6, RX odbiornika → T6 (`SERIAL6`), 5 V i GND |
| 4× Skystars Jupiter 35A | regulatory | sygnał → wyjścia 1–4, zasilanie z PDB (patrz niżej) |
| 4× A2212 1400KV | silniki | po dwa z każdej strony: jeden ciągnący, jeden pchający |
| 2× JX PDI-6221MG | serwa ogona | wyjście 5 (oś pitch) i 6 (oś yaw) |

Kompas M10Q-5883 jest zewnętrzny (płytka nie ma własnego) i wykrywa się sam. Po zamontowaniu ustaw
`COMPASS_ORIENT` zgodnie ze strzałką na module. Kompas i pitot na jednej magistrali I2C: jeśli pitot
się nie wykrywa, spróbuj `ARSPD_BUS` 0 albo 1 i zrestartuj (numer magistrali nie musi zgadzać się z opisem płytki).

## Sensory na płytce

| Element | Szczegóły |
|---|---|
| MCU | STM32F405, 1 MB flash (64 KB zarezerwowane: bootloader, OSD, storage) |
| IMU (SPI1) | MPU6000 **lub** ICM42688 (zależnie od rewizji), auto-detekcja, rotacja YAW_180 jest w hwdef |
| Barometr (I2C) | BMP280 **lub** DPS310, adres 0x76 |
| OSD | analogowe (SPI2), domyślnie włączone |
| Karta SD | SPI3, logi pokładowe |
| Pozostałe | buzzer, 2 LED, brak przełącznika bezpieczeństwa, brak kompasu |

Montaż: strzałka na płytce do przodu, płasko → `AHRS_ORIENTATION=0`.

## Porty szeregowe

| Piny | UART | `SERIALn` | Użycie w baseline | Uwagi |
|---|---|---|---|---|
| USB | OTG1 | 0 | konfiguracja | |
| R1/T1 | USART1 | 1 | MAVLink2 57600 (radio telemetrii) | DMA RX+TX |
| – | – | 2 | – | pusty w hwdef |
| R3/T3 | USART3 | 3 | GPS M10Q (115200, auto-config) | DMA RX+TX |
| R4/T4 | UART4 | 4 | wolny (domyślnie GPS2) | brak DMA na RX |
| R5/T5 | UART5 | 5 | wolny | brak DMA na RX |
| R6/T6 | USART6 | 6 | odbiornik CRSF/ELRS (`SERIAL6_PROTOCOL=23`) | brak DMA na RX – OK dla CRSF |
| R2 | USART2 | 7 | nieużywany | `SERIAL7` istnieje tylko przy `BRD_ALT_CONFIG=1`; domyślnie R2 to wejście timerowe dla SBUS/PPM, a CRSF/ELRS wymaga prawdziwego UART |

## Wyjścia servo/silniki

Wyjścia 1–10 obsługują PWM i DShot. W jednej grupie wszystkie wyjścia muszą mieć ten sam tryb
(PWM albo DShot): **1/2, 3/4, 5/6, 7/8/9, 10**. Na płytce opisane są M1, M2, S3–S8; S9 to pad lutowniczy,
S10 to pin „LED”.

| Wyjście | Grupa | Funkcja w baseline |
|---|---|---|
| 1 | 1/2 | silnik lewy, jeden z pary (`ThrottleLeft`, 73), DShot300 |
| 2 | 1/2 | silnik lewy, drugi z pary (`ThrottleLeft`, 73), DShot300 |
| 3 | 3/4 | silnik prawy, jeden z pary (`ThrottleRight`, 74), DShot300 |
| 4 | 3/4 | silnik prawy, drugi z pary (`ThrottleRight`, 74), DShot300 |
| 5 | 5/6 | ogon, oś pitch (`Elevator`, 19), PWM |
| 6 | 5/6 | ogon, oś yaw (`Rudder`, 21), PWM |
| 7, 8, 9, 10 | – | wolne |

Silniki (DShot) i serwa (PWM) są w osobnych grupach, więc nic się nie wyklucza.

Protokół DShot300 jest założeniem: nie znam firmware regulatorów Jupiter 35A. Jeśli nie przyjmują DShot,
ustaw `SERVO_BLH_OTYPE=0` (PWM), skalibruj ESC i sprawdź zakresy `SERVOn_MIN/MAX`.

## Sterowanie bez lotek – jak to działa w ArduPlane 4.7.1

- `RUDDER_ONLY=1`: stabilizację przechyłu (FBWA, RTL…) wykonuje ster kierunku, czyli oś yaw ogona (wyjście 6).
  Drążek **roll musi trafiać na CH4** (`RCMAP_YAW`), robi to miks w nadajniku; drążek yaw jest wtedy ignorowany.
- `RUDD_DT_GAIN` (domyślnie 20 % w baseline): różnica ciągu lewy/prawy proporcjonalna do wychylenia steru,
  przy pełnym wychyleniu ±(0,5 × gain) gazu. To jedyny natywny różnicowy ciąg w ArduPlane i działa tylko od steru.
- Fizyka: różnica ciągu lewy/prawy daje moment **yaw**, nie roll. Przechył powstaje wtórnie ze sprzężenia
  yaw–roll (wznios skrzydeł/dihedral, niski środek ciężkości). Bez tego sprzężenia samolot będzie się ślizgał,
  a nie przechylał. ArduPlane 4.7.1 nie ma wejścia roll → ciąg, a build na tę płytkę nie ma Lua.
  Bezpośredni roll z silników wymagałby własnego buildu firmware.
- Pitch: oś pitch ogona jako `Elevator`. Kierunek wychyleń i ewentualny `SERVOn_REVERSED` ustal na ziemi.

## Zasilanie i pomiar

- Napięcie wejściowe wg strony ArduPilota: 9–30 V DC.
- Pomiar napięcia: ADC `PC0`, pin ArduPilot `10`, `BATT_VOLT_MULT=11` (domyślny). Zweryfikuj wielometrem.
- Pomiar prądu: ADC `PC1`, pin `11`. Wg strony ArduPilota `BATT_AMP_PERVLT` **trzeba zmienić** względem
  domyślnego 31.7 (skalę podaje dokumentacja czujnika w Twojej wersji płytki); do czasu kalibracji prąd i zużyte mAh są orientacyjne.
  Zakres czujnika na płytce vs suma prądów 4 silników (do 4 × 35 A na ESC) sprawdź w instrukcji Mateksys.
- Serwa JX PDI-6221MG: sprawdź w karcie producenta napięcie zasilania i prąd w stanie utknięcia, zasil szynę serw
  dedykowanym BEC i nie zakładaj, że piny `+` wyjść płytki to zasilają.
- RSSI / analogowy airspeed: `PC5`, pin `15` (nieużywane, pitot jest cyfrowy po I2C).

## Funkcje wycięte z buildu `MatekF405-Wing` (4.7.1)

Brak: Lua scripting, mount/gimbal, ICE/EFI, optical flow, ADS-B, EKF2, proximity, parachute, winch.
Są: EKF3, QuadPlane, airspeed (MS4525/MS5525/SDP3X/ASP5033/analog), CRSF/SBUS/IBUS/SUMD/GHST, fence, rally,
soaring, logowanie na SD. Pełna lista: `features.txt` obok firmware na firmware.ardupilot.org.
`tools/check_params.py` odrzuca parametry niedostępnych funkcji.
