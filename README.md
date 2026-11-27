# lit-skydio — sim-to-real on a quadrotor (Skydio x2)

Part of **[LitSim](https://github.com/Vijay-V-Scientific/litsim)** by V-Scientific
— a light MuJoCo simulation, control and task layer for robotics research.

This is the rotorcraft experiment: hold a hover, then survive a lateral gust, on a
free-flying body where four rotors must be mixed into a body wrench — lift plus roll,
pitch and yaw torques — and that mixing is usually where an index guess goes wrong.

## The experiment

The Skydio x2 flies a free joint (no ground): a pilot runs a position PD to tilt
setpoints, an attitude PD turns those into body torques, and LitSim's `RotorMixer`
allocates `[lift, roll, pitch, yaw]` to the four rotor forces through the **real
wrench-allocation matrix** — built from each rotor site's offset and gear axis
(`A = pinv([ẑ·ℓ; r×ẑ; ẑ])`), not a hardcoded index pattern. A constant **2.5–3.0 N
gust** hits the drone at t=3 s. Two controllers:

- **open-loop** — the nominal hover thrust, no feedback: it cannot hold height or
  fight the gust.
- **closed-loop** — position → attitude → `RotorMixer`, through the full
  `LoopbackBridge`.

LitSim randomises mass ±20%, gain ±20%, damping 0.5–2.0×, timestep ±20% and runs on
16 unseen worlds.

## Measured result

| | open-loop hover | closed-loop pilot |
|---|---|---|
| 16 randomised worlds, drift after gust (15 cm / 5 cm tol.) | **0 / 16** | **16 / 16** |
| worst / median drift after gust | 76 cm median | ≤1.0 cm |
| max open-loop height error | up to 15.9 m (free body) | — |

With no feedback the drone sinks (free body, nothing to hold it) and the gust
flings it; the closed-loop pilot recovers from every gust within a centimetre.

## Install & run

```bash
python -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python skydio_hover_s2r.py              # add --worlds 32 for more samples
```

Headless (no display): prefix with `MUJOCO_GL=egl`.

## Files

- `skydio_hover_s2r.py` — the whole experiment; prints the table above.
