# ORBIT-ZERO — 12-Byte 3U CubeSat ADCS & Radiation-Hardened Flight Core

**Lead Architect:** `jk` | **License:** [MIT License](LICENSE) | **Downlink:** `0.09375 KB/s @ 8 Hz`

> *Started as a joke ("let's build a spaceship in 12 bytes"), ended up with a working Zero-Allocation 3-Axis Reaction Wheel ADCS, STM32H7 TMR/IWDG Flight Software, Ground Station CRC-16 Unpacker, and a 60 FPS 3D WebGL-free Simulator.* 🛰️🍊🍌🍊

> **NON-PROFIT EDUCATIONAL & ZERO-LIABILITY DISCLAIMER (TH / 中文 / EN)**
> - **🇹🇭 ไทย:** โปรเจกต์นี้เป็น **งานวิจัยและสื่อการเรียนรู้โอเพ่นซอร์สเพื่อสาธารณประโยชน์ ไม่แสวงหาผลกำไร** (ระดับต้นแบบซอฟต์แวร์/จำลอง TRL 3–4) ไม่ใช่ฮาร์ดแวร์การบินที่ผ่านการรับรองขึ้นสู่อวกาศจริง (TRL 9) **ผู้จัดทำไม่รับผิดชอบในทุกกรณี หากมีการนำไปต่อยอดใช้งานจริงแล้วเกิดความเสียหายต่ออุปกรณ์ ดาวเทียม ทรัพย์สิน หรือชีวิต**
> - **🇨🇳 中文:** 本项目为**非营利性开源研究与教学原型（TRL 3–4 仿真级）**，并非经过航天认证的飞行硬件（TRL 9）。**如任何人将其用于二次开发或实际应用，作者对任何情况下造成的设备、卫星、财产损失或人身伤亡概不负责。**
> - **🇬🇧 English:** Non-profit open-source educational & simulation prototype (TRL 3–4) for public benefit. Not flight-certified space hardware (TRL 9). **The authors assume ZERO liability under any circumstances for any damage to equipment, spacecraft, property, or human life.**

---

## Included Files
- **[orbit_zero_3d_sim.html](orbit_zero_3d_sim.html):** Single-File Zero-Dependency **60 FPS 3D CubeSat Simulator** (open in any browser — test Detumble, Nadir Pointing `< 0.05°`, Reaction Wheel Desaturation `> 6,000 RPM`, and Cosmic Ray SEU Failover to `ECU-B`).
- **[orbit_zero_adcs.c](orbit_zero_adcs.c):** Single-File Zero-Allocation **12-Byte (`32/32/32`)** ADCS Core (`sizeof == 12 Bytes`).
- **[orbit_zero_flight_stm32h7.c](orbit_zero_flight_stm32h7.c):** Radiation-Hardened **100 Hz ARM Cortex-R / STM32H7** Flight Software with **TMR Majority Voter**, **50 ms Hardware IWDG -> ECU-B Failover Relay**, and **Ground Station CRC-16/CCITT Bit-Unpacker**.
- **[verify_orbit_zero.py](verify_orbit_zero.py):** 4-Case Automated Aerospace Audit (`Pointing Error = 0.00230° < 0.05°`).
