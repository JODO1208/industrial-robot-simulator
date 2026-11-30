# Mitwirken

Danke für Ihr Interesse an RoboSim!

## Entwicklung

```bash
npm install
npm run dev      # Dev-Server
npm test         # Unit-Tests (Vitest)
npm run build    # Typecheck + Produktions-Build
```

## Leitlinien

- **Rechenlogik gehört nach `src/core`** und darf nicht von React, three.js oder dem Store abhängen.
- **Jede neue Berechnung braucht Tests** in `tests/` – möglichst gegen analytische Lösungen oder physikalische Invarianten (z. B. Energie-/Leistungsbilanz, Symmetrie, Grenzwerte).
- **Keine erfundenen Werte als Realität ausgeben.** Angenommene Parameter als Beispielwerte kennzeichnen und in `docs/MODEL.md` dokumentieren, inklusive Grenzen des Modells.
- **Sicherheitsbezug**: Formulierungen dürfen nicht nahelegen, dass die Software reale Sicherheit gewährleistet (siehe `docs/SAFETY.md`).
- TypeScript im `strict`-Modus; `npm run build` muss fehlerfrei durchlaufen.

## Pull Requests

1. Branch anlegen, Änderung mit Tests umsetzen
2. `npm test` und `npm run build` lokal ausführen
3. PR mit kurzer Beschreibung des Modells/Verfahrens und ggf. Literaturhinweis öffnen
