# Gemini Helium 4 (`HL`) Hillclimb Journal

Clean-room submarine & torpedo controller (`se.hirt.searobots.sub.geminihelium4.GeminiHelium4Sub`) vs SeaRobots 0.1.5 built-in house pool (`claude`, `codex`, `gemini`).

## Rules & Constraints
- No reading of `claude`, `codex`, `gemini` packages or sibling sub repos/transcripts.
- Observe only match results, physical events (positions, launches, damage), and submarine status text.
- Local commits only on `main` (never `git push`).

## Engine Physics Facts Verified (SeaRobots 0.1.5)
- World: circular radius `7000 m`, `50 Hz`, `120 min` combat, `8` torpedoes, `1000 HP`, rated `-400 m`, crush `-700 m`.
- Sub: `maxSpeed = 15 m/s`, `baseSlDb = 90`, `-15 dB` clutch off, `+2 dB/(m/s)`, cavitation `5.0 + 0.02*|z|` m/s (up to `+15 dB`), surface noise above `-50 m` (`+5 dB`), control flow noise `8*(v/15)^2*defl^2`, baffle rear `±50°` (`+20 dB`).
- Sonar: spreading `10*log10(r)`, island `+30 dB/cell`, ridge up to `+15 dB/cell`, thermocline `-2 dB` same side vs `+5..12 dB` crossing, active `SL=220 dB`, sub cooldown `250 ticks` (5s), torp cooldown `50 ticks` (1s), active range/depth noise `2%`.
- Torpedo: `maxSpeed = 23 m/s`, fuel `240 s` (~5520m), tube hold `1s` + eject `3 m/s + max(0, sub.speed)`, arming `100 ticks` (2s), own-sub fuse immunity `250 ticks` (5s), `blastRadius = 50 m`, `minFuseRadius = 5.0 m`, damage `1200 * (1 - d/50)^2` (`d=5m -> 972 dmg`, `d<=4.35m -> 1000+ one-shot`).

## Experiment Log
| Iter | Commit / Change | Games | vs Claude | vs Codex | vs Gemini | Total / Notes |
|---|---|---|---|---|---|---|
| v1 | Baseline clean-room (Kalman, thermocline stealth/ducting, A* sub+torp mission, FFI dead-reckoning, 3D PN + CPA detonate, beam-clear + ridge evade, 2-torp pincer) | TBD | TBD | TBD | TBD | Initial build |
