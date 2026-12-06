# Session handoff: ESP32-S3 migration kickoff

Session saved on 2026-12-06. Branch: `claude/elegant-meitner-xhhrx6`.
This file holds everything a new Claude Code session (any account) needs to pick up exactly where this one stopped. It records the conversation itself; the work products are the files listed in §3.

---

## 1. What the owner asked for (original request, faithfully restated)

The owner asked to initialize `CLAUDE.md` and set these goals and rules:

1. **ESP32-S3 port.** Make new connections and code on an **ESP32-S3-WROOM** to replace the STM32 in the biped. Introspect every component (telemetry, RX, the WROOM code logic and structure), **teach the owner**, and proceed. Integrate the **AX-12** servos. Use a **BNO08x** instead of the MPU6050. Use a **3S 3300 mAh** battery. The **L298N** is a bottleneck and heats up a lot, and its regulator was used to power the STM32, sensors and AX-12. How should voltage be distributed for the 5 V main rail? Should the motor driver be replaced (DRV88xx?) or kept? Should a buck converter be used?
2. **Laptop model.** Set up a good, faithful model of the real biped on the laptop. Ask the owner for every dimension, diameter and mass, from A to Z, including mass and COM. **Everything must be reconfirmed by the owner.** Tell the owner exactly what to do to get each value precisely.
3. **Comms.** Should micro-ROS be used? Or normal telemetry with normal PlatformIO code? Or Wi-Fi (Wi-Fi upload and micro-ROS over Wi-Fi are both possible on the ESP32)? What will the latency be? The loop will go from 100 Hz to **200–400 Hz**: is that required?

**Standing rules from the owner (as heavy as the goals):**
- Deal with the questions first: give a **report** containing each question, the reasoning, and why each option was picked. **Then** ask the owner questions.
- **It is Claude's job to teach what happens in each and every line**, so the owner never goes blind on Claude's decisions and has a firm hold on the robot.
- **Roadmap / look-ahead:** first tune the **PID on the ESP32** ("esptune") with every parameter perfect and look at the results, then build the model and do **LQR**, then weigh in **RL**.

These rules are also encoded in [`/CLAUDE.md`](../CLAUDE.md), which every new session loads automatically.

---

## 2. What was done in this session

1. Read the repo, the skills, and the **actual** `rcbfw/firmware/src/main.cpp` (`loop`, `setup`, IMU, AX-12 tasks, telemetry, `readRC`), not just the docs.
2. Checked datasheet facts by web search: DRV8871, DRV8833, Cytron MDD3A, BNO08x rates, BNO08x I²C clock stretching on ESP32, ESP32-S3 strapping pins.
3. Wrote `CLAUDE.md`, the migration report, and the parameter sheet. Committed and pushed them in 3 commits (`7184583`, `682fd5e`, `98be331`).
   - Note: the first commit pushed a YAML syntax error, which the second commit fixed.
4. **No ESP32 firmware has been written yet, on purpose.** The pin map, motor driver and AX-12 circuit depend on the owner's answers (§5).

### Findings from the real code (not in the old docs)
- Control is **2 layers**: velocity → lean (P plus a `trim_bias` integrator that only learns while settled), then lean → PWM PID. There is no 3-layer position cascade.
- Encoders use **1× decoding** (RISING on channel A only). The ESP32 PCNT gives 4× for free.
- I²C runs at the **default 100 kHz** (~1.4 ms per tick).
- Motor PWM is the default `analogWrite` at 8 bit. Gains are in **PWM counts and counts/s**, not SI, so they won't transfer to the new hardware.
- Telemetry was cut to **10 Hz** because the 3DR link saturated (`latency_test.py`: 97% PING loss).
- The AX-12 parser **relies on the 10 kΩ-hack echo** (READ = 8 echo + 10 reply bytes).
- Verified RC map: Ch3 drive, Ch4 steer, Ch5 IMU-cal, Ch6 target=0, **Ch7 arm**, Ch8 trim, Ch9 leg select, Ch10 crouch. The `main.cpp` header at L13–20 is stale.

### Recommendations given (full reasoning in the report)
- **Q1 hardware:**
  - Replace the L298N with **2× DRV8871**, or a **Cytron MDD3A** if motor stall current is above ~2.5 A. **DRV8833 is ruled out**: its 10.8 V recommended / 11.8 V absolute maximum is below 3S at 12.6 V.
  - Power from a **separate 3 A buck** for the 5 V rail. Servos and drivers run from the battery behind a fuse, with bulk caps. Add an ADC1 battery-sense divider.
  - **ESP32-S3 pins are not 5 V tolerant**, so the owner must measure the signal levels.
  - AX-12 via a direction-controlled buffer (HCT126 at 5 V for TX, LVC125 at 3.3 V for RX), with the UART in RS-485 mode. This removes the echo, so the parser changes.
  - **BNO08x over SPI**, using Game Rotation Vector plus the calibrated gyro.
  - **PlatformIO + Arduino-ESP32 core**, FreeRTOS: control on core 1 (timer-driven), comms/RC/legs on core 0.
- **Q2 model:**
  - **MuJoCo**, because the 5-bar leg is a closed chain and URDF only handles trees.
  - Build two models: a reduced wheeled-inverted-pendulum model (for LQR) and a full MJCF from the CAD meshes.
  - Measure in Phase M1 now and Phase M2 after the new electronics are mounted.
  - Validate with a **free-fall test**.
- **Q3 comms:**
  - **No micro-ROS for now**. The controller runs onboard, so link latency never sits inside the balance loop.
  - **Custom binary protocol over Wi-Fi UDP** plus OTA. FlySky stays as the independent arm/kill link.
  - Measure latency with a PING/PONG test.
  - **Balance loop at 200 Hz, IMU at 400 Hz**, with the rate as one constant to compare 100/200/400 Hz empirically.
  - **Move to SI units** at port time, which LQR needs anyway.

---

## 3. Files produced (all on this branch)

| File | What it is |
|---|---|
| [`CLAUDE.md`](../CLAUDE.md) | Owner's rules, verified `rcbfw` architecture, known doc conflicts, commands |
| [`docs/ESP32_S3_Migration_Report.md`](ESP32_S3_Migration_Report.md) | The full report: each question → recommendation → reasoning → rejected options → what would flip it; DRAFT pin map; measurement procedures; the question list |
| [`model/robot_params.yaml`](../model/robot_params.yaml) | Every physical value, `status: UNCONFIRMED` until the owner measures it |
| `docs/SESSION_HANDOFF.md` | This file |

---

## 4. Where the work stopped / next steps

1. **Waiting on the owner's answers** to the questions below.
2. After the answers: finalize the pin map (also check Espressif's *power-up glitch* table for the motor pins), then create the new firmware folder (suggested `robot_control_suite/esp32s3_bal/`) and port module by module, teaching line by line and comparing old vs new.
   - Suggested order: motor driver + PCNT encoders → BNO08x → control task (SI units) → Wi-Fi UDP telemetry + GUI → RC → AX-12 bus.
3. Owner does the Phase M1 measurements in parallel and fills `model/robot_params.yaml`.

## 5. Open questions for the owner (unanswered)

1. Exact ESP32-S3 board and module marking (e.g. WROOM-1 N16R8); photos of both sides.
2. Which BNO08x breakout, and does it have PS0/PS1 jumpers?
3. Motor exact model and gear ratio, plus stall current at 11.1 V (hold the wheel for < 2 s).
4. Battery C-rating and connector.
5. Multimeter readings: AX-12 DATA idle, encoder high level at 5 V and at 3.3 V supply, iBUS signal, 3DR TX.
6. Motor driver: 2× DRV8871 or Cytron MDD3A, and which can be bought?
7. Keep the 3DR radio (outdoor range) or go Wi-Fi only plus FlySky?
8. Wi-Fi: robot joins the home router, or robot runs its own access point?
9. What exactly does "esptune" mean: a tool, or just tuning on the ESP32?
10. Laptop OS, CPU, RAM, and NVIDIA GPU? (decides MuJoCo CPU vs MJX/Isaac)
11. CAD: what is `Configuration_1`, and how do `tibia_1` and `tibia_2` differ?
12. Name for the new firmware folder.

---

## 6. How to resume in a new session

Paste this as the first message of the new session:

> Read `CLAUDE.md`, `docs/SESSION_HANDOFF.md` and `docs/ESP32_S3_Migration_Report.md`. Continue the ESP32-S3 migration from where the handoff says it stopped. Here are my answers to the open questions: …
