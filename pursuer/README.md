# Moved

This folder is not a project.

- On-drone pursuit, the flight-controller interface, and telemetry send live in drone-backend `on_drone/`.
- Operator UI is the sibling `operator` repo.
- Tango 2 sticks and the manual override switch are the `tango` repo (`tango fly`).
- Acoustics are `sentinel`. Radar is `radar`. Fusion is `roaree`.

`on_drone/acoustic` and `on_drone/rf` raise `ImportError` on purpose so a second copy of those systems is not started here.
