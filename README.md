# Project Ensavid

Baseline konfiguracji ArduPilot (ArduPlane) dla samolotu RC na kontrolerze **Matek F405-Wing V2**:

Pełna lista połączeń sprzętowych (przewód po przewodzie): [`docs/wiring.md`](docs/wiring.md).

## Set-up

1. Wgraj firmware (patrz `docs/bring-up.md`, krok 1).
2. W Mission Plannerze / MAVProxy wczytaj `params/baseline.param`. (Soft z ardupilota)
3. Zrestartuj FC i przejdź checklistę z `docs/bring-up.md`.

## Walidacja parametrów
Przetestowany i zdevelopowany z mojej strony skrypcik do testowania czy nie jest nadpisywany baseline, czy nie sa wykorzystywane funkcje wyciete z buildu dla tego FC (ogarniczenie pamieciowe). Do uruchomienia po kazdej zmianie softu ardu-pilota na nowsza, bo moga sie zmienic nazwy parametrow
```
python3 tools/check_params.py
```

## Założenia baseline'u (WSTEPNE)

- Sterowanie: ogon obracany dwoma serwami (pitch → `Elevator`, yaw → `Rudder`), Roll przez ster kierunku (`RUDDER_ONLY`) wspierany różnicą ciągu lewy/prawy. Drążek roll musi iść na CH4 w nadajniku.
- Napęd: 4 silniki A2212 1400KV, regulatory Jupiter 35A na DShot300 (wyjścia 1–4). Po dwa z każdej strony, jeden ciągnący i jeden pchający, wszystkie dają ciąg do przodu. Protokół DShot to założenie, bo nie znam firmware regulatorów.
- Odbiornik RadioMaster RP1 V2 (ELRS, CRSF) na UART6; telemetria na UART1; GPS Matek M10Q-5883 na UART3 i I2C; pitot Matek ASPD-4525 na I2C.
- Przełącznik trybów 3-pozycyjny na CH5: MANUAL / FBWA / RTL.
- Pakiet LiPo 3S.

Wartości zależne od konkretnego płatowca (prędkości, trymy, PID-y, kierunki serw, pojemność pakietu)
celowo **nie** wchodzą do baseline'u i beda project specific.
