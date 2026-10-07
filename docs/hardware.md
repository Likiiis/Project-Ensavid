# Sprzęt: Matek F405-Wing V2

Źródło: `libraries/AP_HAL_ChibiOS/hwdef/MatekF405-Wing/hwdef.dat` (ArduPilot master, sprawdzone przy
tworzeniu baseline'u) oraz `features.txt` buildu 4.7.1. Upstream ma jeden target `MatekF405-Wing`
obsługujący rewizje płytki; IMU i barometr są wykrywane automatycznie. Nie sprawdzałem osobno różnic
V1/V2 w dokumentacji producenta – zweryfikuj napięcia i piny BEC z instrukcją Mateksys.

## Sensory na płytce

| Element | Szczegóły |
|---|---|
| MCU | STM32F405, 1 MB flash (64 KB zarezerwowane: bootloader, OSD, storage), kwarc 8 MHz |
| IMU (SPI1) | MPU6000 **lub** ICM42688 (zależnie od rewizji), auto-detekcja, rotacja YAW_180 jest już w hwdef |
| Barometr (I2C) | BMP280 **lub** DPS310, adres 0x76 |
| Kompas | **brak** – wymagany zewnętrzny (I2C1 SCL/SDA), autodetekcja na magistrali |
| OSD | analogowe (MAX7456/AT7456E, SPI2), domyślnie włączone |
| Karta SD | SPI3, logi pokładowe |
| Pozostałe | buzzer, 2 LED, brak przełącznika bezpieczeństwa |

Montaż: strzałka na płytce do przodu, płasko → `AHRS_ORIENTATION=0`.

## Porty szeregowe

Opis na płytce (R1/T1 itd.) ↔ numer w ArduPilot:

| Piny | UART | `SERIALn` | Domyślne użycie w baseline | Uwagi |
|---|---|---|---|---|
| USB | OTG1 | 0 | konfiguracja | |
| R1/T1 | USART1 | 1 | MAVLink2 57600 (radio telemetrii) | DMA RX+TX – dobre dla szybkich łączy |
| R2 | USART2 | 7 | alternatywne wejście RC | tylko RX; główne wejście RC (SBUS/PPM) idzie na timerze PA3 |
| – | – | 2 | – | `SERIAL2` jest pusty w hwdef |
| R3/T3 | USART3 | 3 | GPS (115200, auto-config) | DMA RX+TX |
| R4/T4 | UART4 | 4 | wolny | brak DMA na RX |
| R5/T5 | UART5 | 5 | wolny | brak DMA na RX |
| R6/T6 | USART6 | 6 | odbiornik CRSF/ELRS (`SERIAL6_PROTOCOL=23`) | brak DMA na RX – OK dla CRSF |

Jeśli odbiornik jest SBUS: podłącz do R2 i zostaw `RC_PROTOCOLS` domyślne; wtedy `SERIAL6_PROTOCOL`
można ustawić na `-1`. Odbiornik CRSF wymaga linii TX i RX (telemetria zwrotna).

## Wyjścia PWM (servo)

Wyjścia w jednej grupie timera dzielą częstotliwość/protokół.

| Wyjście (`SERVOn`) | Timer | Funkcja w baseline |
|---|---|---|
| 1 | TIM4 | lotka (`SERVO1_FUNCTION=4`) |
| 2 | TIM4 | lotka (`SERVO2_FUNCTION=4`; jedno z serw zwykle trzeba odwrócić `SERVO2_REVERSED`) |
| 3 | TIM3 | ster wysokości (19) |
| 4 | TIM3 | ster kierunku (21) |
| 5 | TIM8 | gaz / ESC (70) |
| 6 | TIM8 | wolne (np. klapy) – ta sama grupa co gaz, więc PWM 50 Hz |
| 7, 8, 9 | TIM1 | wolne |
| 10 | TIM2 | wolne (współdzielony z pinem LED) |

Wyjścia 1–10 są wyłącznie PWM w tym hwdef (brak dedykowanych pinów DShot/bidirectional).

## Zasilanie i pomiar

- Pomiar napięcia: ADC `PC0`, pin ArduPilot `10`, mnożnik domyślny 11.
- Pomiar prądu: ADC `PC1`, pin `11`, domyślnie 31.7 A/V.
- RSSI / analogowy airspeed: `PC5`, pin `15`.
- Wartości domyślne z hwdef to punkt startowy – **skalibruj wielometrem i wattometrem** (patrz `docs/bring-up.md`).

## Funkcje wycięte z buildu `MatekF405-Wing` (4.7.1)

Brak: Lua scripting, mount/gimbal, ICE/EFI, optical flow, ADS-B, EKF2, proximity, parachute, winch.
Są: EKF3, QuadPlane, airspeed (MS4525/MS5525/SDP3X/ASP5033/analog), CRSF/SBUS/IBUS/SUMD/GHST, rangefinder
Benewake (UART), fence, rally, soaring, logowanie na SD. Pełna lista: `features.txt` obok firmware na
firmware.ardupilot.org. `tools/check_params.py` odrzuca parametry niedostępnych funkcji.
