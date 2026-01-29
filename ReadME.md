# rtos-signal-zephyr — Zephyr RTOS + EKF (QEMU)

A laptop-only, project using **Zephyr RTOS** running on **QEMU (qemu_x86)**.  
Implements a real-time task pipeline (priorities + bounded queues + timers) where the worker task runs a **2-state IMU EKF** (angle + gyro bias).


**RTOS / Real-time**
- Preemptible **threads with explicit priorities** (control / EKF worker / background load)
- **Bounded inter-thread message passing** via `k_msgq` (backpressure handling)
- **Periodic release** using `k_timer` (100 Hz loop)
- **Timing instrumentation**: release jitter + deadline-miss counting

**Estimation / Controls**
- 2-state EKF: `x = [angle, gyro_bias]`
- Predict step uses gyro rate; update step uses accel-derived angle (simulated measurements)
- Runs in the worker thread to model a real embedded “sensor → filter → output” pipeline

## Architecture
k_timer @ 100 Hz
↓
control thread (prio 0)

measures jitter + deadlines

generates simulated IMU packet

pushes to bounded k_msgq
↓
EKF worker thread (prio 2)

EKF predict + update per packet

prints fused angle + bias periodically
↓
background load thread (prio 5)

adds CPU load to stress scheduling / timing


## Requirements
- Windows + **WSL2 (Ubuntu)** recommended
- A Zephyr workspace already set up with:
  - `west`
  - Zephyr SDK toolchain
  - QEMU

(If you already ran `samples/hello_world` on `qemu_x86`, you’re good.)

## Build & Run (QEMU)
From WSL:

```bash
# activate your Zephyr python env (example path)
source ~/zephyrproject/.venv/bin/activate

# build from Zephyr base, pointing to this app
cd ~/zephyrproject/zephyr
west build -p always -b qemu_x86 /home/aydan/zephyrproject/apps/rtos_signal
west build -t run

