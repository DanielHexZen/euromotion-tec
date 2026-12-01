# Auftrag: Phasen 3–6 in `phase7-integration` zusammenführen

Arbeite im Worktree `/Users/danielappel/Developer/euromotion-tec-phase7` (Branch `phase7-integration`).
Lies zuerst `CLAUDE.md` (Regeln, Hard rules) und nutze den `/ponytail`-Skill. Sprache mit mir: Deutsch.

## Ziel

Ein Stand auf `phase7-integration`, den wir einmal flashen und dann Phase für Phase **per Parameter**
zuschalten. Auf dem Fahrzeug verhält er sich nach dem Start wie Phase 3 (alles aus Phase 4–6 aus).

## Grenzen

- **Nur `phase7-integration` ändern.** `phase3-sensors`, `phase4-telemetry`, `phase5-course`,
  `phase6-obstacles` und `main` bleiben unverändert (wir testen Phase 4 dort einzeln).
- Kein CubeMX-Regenerate, kein Flashen, kein Push ohne meine ausdrückliche Zustimmung.
- Commit pro Schritt, Commit-Message mit REQ-/D-IDs (wie im Log üblich).
- `docs/PHASE7_INTEGRATION.md` liegt ungetrackt im Worktree: behalten, Status nachziehen, mitcommitten.

## Schritte

1. `git status` sauber (bis auf die Datei oben), `git fetch`.
2. **Merge `phase3-sensors`** (Stand 0837beb; `phase7` hat Phase 3 nur bis 6f69484).
   Neu darin: D-91 (Offsets 607–609 `vl_off_*`, `lat_h` 0.0865), D-92 (`POSE` im Autoprint,
   `tools/track_plot.py`, `docs/COURSE_SURVEY.md`, `tools/course_jardin.yaml`), Testanpassungen.
3. **Merge `phase5-course`**, dann **`phase6-obstacles`**.
4. Nach **jedem** Merge: `make -C test` grün, `python3 tools/track_plot.py --selftest`,
   `python3 tools/vls_eval.py --selftest`, dann Merge-Commit.

Konfliktregeln:
- `par_table.h`: alle Zeilen behalten, Parameter-IDs eindeutig, nie wiederverwenden (REQ-PAR-05).
- `FIRMWARE_SPEC.md`: Entscheidungen D-88 … D-92 alle behalten, nach Nummer sortiert; Version
  auf die höchste der Branches + 1 setzen; Parametertabelle §10.4 vollständig.
- `msn.c`, `app.c`, `test/Makefile`, `tlm*`: beide Seiten fachlich zusammenführen, nicht eine Seite
  verwerfen. Im Zweifel stoppen und mich fragen.
- `CLAUDE.md`, `docs/PHASE*.md`: beide Inhalte behalten.

## Danach: Schalter als Parameter (neue Commits)

Alles Standard **aus**, umschaltbar nur im Stand (`PAR_S`). Vor dem Anlegen prüfen, dass die IDs
auf keinem Branch und in keiner Spec-Tabelle vorkommen (auch nicht als „retired“).

| Schalter | Umsetzung |
|---|---|
| Ausweichen in AUTO (Phase 6) | neuer Parameter `evd_en` (Vorschlag ID 759), 0 = kein `AUTO_EVADE`, Verhalten wie Phase 3 (Hindernis: warten/stoppen) |
| L1-Landmarken + S2-Maskierung (Phase 5, heute `FEAT_LAT`) | `FEAT_LAT` entfernen, Code immer kompiliert, neuer Parameter `lat_en` (Vorschlag ID 675), 0 = keine Landmark-Updates, keine S2-Maskierung |
| Funk-Port (Phase 4) | `com1_mode` (901) Standard **0 = Text**, bis H11b bestanden ist |

Bleiben Compile-Schalter: `FEAT_IMU`, `FEAT_VL`, `FEAT_CAPTURE`, `FEAT_FWD_ZONES` (0).
Pro Schalter ein Host-Test, der die REQ-ID nennt und zeigt: Standard aus = Phase-3-Verhalten,
an = neues Verhalten (`t_msn`, `t_lat`/`t_edge_aid`, `t_link` o. ä.). SIL `rect10` grün mit allen aus.

Spec: neue Entscheidung **D-93** (Schalter als Parameter statt `FEAT_*`, Abweichung von der Regel
in `CLAUDE.md`, Begründung: ein Flash-Stand, Phasen per Parameter zuschalten; `com1_mode` 0 bis
H11b) in §18.2, Parametertabelle §10.4 ergänzen. `CLAUDE.md` „Current state“: eine Zeile Phase 7.

## Prüfen vor der Rückmeldung

- `make -C test` grün (alle Tests + SIL).
- ARM-Syntaxcheck aller geänderten Fahrzeugdateien mit dem CubeIDE-Compiler, z. B.
  `$(ls -d /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*macosaarch64*/tools/bin)/arm-none-eabi-gcc -std=gnu11 -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F446xx -ICore/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -Wall -Wextra -Wdouble-promotion -Og -fsyntax-only <datei>`
  (im Ordner `Challenge_TestHC`). Den echten Debug-/Release-Build und die RAM-Belegung
  (`FEAT_CAPTURE` 48 KB + alles) prüfe ich in CubeIDE.

## Rückmeldung an mich

Kurz: Merge-Konflikte und wie gelöst, neue Parameter-IDs, Testergebnis, offene Punkte.
Danach auf dem Fahrzeug (mache ich): H11b auf dem Tisch, Phase-0-Regression, dann Phasen zuschalten.
