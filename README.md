# Project Ensavid

Baseline konfiguracji ArduPilot (ArduPlane) dla samolotu RC na kontrolerze
**Matek F405-Wing V2**: 4 silniki (po dwa z każdej strony, push-pull), brak lotek, ogon obracany na dwóch osiach, zasilanie 3S.

| | |
|---|---|
| Firmware | ArduPlane **4.7.1** (stable), target `MatekF405-Wing` |
| Pin wersji | [`ardupilot.version`](ardupilot.version) |
| Parametry | [`params/baseline.param`](params/baseline.param) |
| Sprzęt | [`docs/hardware.md`](docs/hardware.md) – lista części, porty, wyjścia, okablowanie, sterowanie bez lotek |
| Uruchomienie | [`docs/bring-up.md`](docs/bring-up.md) – flash, kalibracje, testy przed pierwszym lotem |

## Użycie

1. Wgraj firmware (patrz `docs/bring-up.md`, krok 1).
2. W Mission Plannerze / MAVProxy wczytaj `params/baseline.param`.
3. Zrestartuj FC i przejdź checklistę z `docs/bring-up.md`.

## Walidacja parametrów

```
python3 tools/check_params.py
```

Skrypt (sama biblioteka standardowa Pythona) pobiera metadane parametrów dla przypiętej wersji
firmware (cache w `.cache/`) i sprawdza: nieistniejące nazwy, zakresy, duplikaty, parametry funkcji
wyciętych z buildu tej płytki (Lua, mount, ICE, EKF2…) oraz to, czy nakładka nie nadpisuje baseline'u.
Nazwy parametrów zmieniają się między wersjami (np. `ARMING_CHECK` → `ARMING_SKIPCHK`), więc uruchamiaj go
po każdej zmianie w `params/` i przy podbijaniu wersji w `ardupilot.version`.

## Założenia baseline'u (do potwierdzenia)

- Sterowanie: ogon obracany dwoma serwami (pitch → `Elevator`, yaw → `Rudder`), **bez lotek**. Roll przez ster kierunku
  (`RUDDER_ONLY`) wspierany różnicą ciągu lewy/prawy. Drążek roll musi iść na CH4 w nadajniku.
- Napęd: 4 silniki A2212 1400KV, regulatory Jupiter 35A na DShot300 (wyjścia 1–4). Po dwa z każdej strony, jeden ciągnący
  i jeden pchający, wszystkie dają ciąg do przodu. Protokół DShot to założenie, bo nie znam firmware regulatorów.
- Odbiornik RadioMaster RP1 V2 (ELRS, CRSF) na UART6; telemetria na UART1; GPS Matek M10Q-5883 na UART3 i I2C;
  pitot Matek ASPD-4525 na I2C.
- Przełącznik trybów 3-pozycyjny na CH5: MANUAL / FBWA / RTL.
- Pakiet LiPo 3S.

Wartości zależne od konkretnego płatowca (prędkości, trymy, PID-y, kierunki serw, pojemność pakietu)
celowo **nie** wchodzą do baseline'u – patrz sekcje 6–7 w `docs/bring-up.md`. Ważne: różnica ciągu lewy/prawy daje yaw,
a przechył powstaje wtórnie ze sprzężenia yaw–roll płatowca (szczegóły w `docs/hardware.md`).
