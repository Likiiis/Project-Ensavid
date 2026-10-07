# Project Ensavid

Baseline konfiguracji ArduPilot (ArduPlane) dla samolotu RC na kontrolerze
**Matek F405-Wing V2** (3–6S).

| | |
|---|---|
| Firmware | ArduPlane **4.7.1** (stable), target `MatekF405-Wing` |
| Pin wersji | [`ardupilot.version`](ardupilot.version) |
| Parametry | [`params/baseline.param`](params/baseline.param) + jedna nakładka z [`params/overlays/`](params/overlays) |
| Sprzęt | [`docs/hardware.md`](docs/hardware.md) – porty, wyjścia, okablowanie |
| Uruchomienie | [`docs/bring-up.md`](docs/bring-up.md) – flash, kalibracje, testy przed pierwszym lotem |

## Użycie

1. Wgraj firmware (patrz `docs/bring-up.md`, krok 1).
2. W Mission Plannerze / MAVProxy wczytaj `params/baseline.param`, potem
   `params/overlays/battery-<N>s.param` odpowiadający Twojemu pakietowi (3S / 4S / 6S).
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

Baseline zakłada poniższą konfigurację. Jeśli Twoja jest inna, trzeba to zmienić w `params/baseline.param`:

- Płatowiec klasyczny: 2× lotka, ster wysokości, ster kierunku, 1 silnik ciągnący (nie latające skrzydło, nie V-tail).
- Odbiornik CRSF/ELRS na UART6 (R6/T6); telemetria na UART1; GPS na UART3 + zewnętrzny kompas na I2C1.
- Brak czujnika prędkości powietrza (pitot).
- Przełącznik trybów 3-pozycyjny na CH5: MANUAL / FBWA / RTL.
- Pakiet LiPo 3S, 4S lub 6S (wybór nakładki).

Wartości zależne od konkretnego płatowca (prędkości, trymy, PID-y, kierunki serw, pojemność pakietu)
celowo **nie** wchodzą do baseline'u – patrz sekcja „Po pierwszych lotach” w `docs/bring-up.md`.
