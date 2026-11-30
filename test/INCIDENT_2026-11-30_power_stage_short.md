# Incident log — power-stage short after J1 interaction

**Date recorded:** 2026-11-30  
**Branch:** `trike-adaptation`  
**Firmware source under investigation:** `trike adaptation/Src/`  
**Status:** hardware fault remains; diagnosis in progress.

## 1. Confirmed observations (reported by the board owner)

- The MOSFET removed from the board is considered **100% failed** by the owner.
- Removing that MOSFET did **not** clear the short circuit: a short remains across the board power input (B+ to B−).
- The owner will continue component-level diagnosis.
- The board must remain disconnected from the battery and charger while the power-stage short persists.
- A photograph of the underside of the board and the removed MOSFETs was supplied in the incident conversation on 2026-11-30. The photograph is evidence in the conversation; it is not embedded in this Markdown file.

## 2. Event context

The power-stage failure followed the earlier J1 interaction/shorting attempt. The exact electrical path and causal chain have **not** been established. Do not state that firmware, J1, or a specific timer event is the proven root cause until the hardware topology and failure evidence support that conclusion.

Earlier reported measurements:
- B+ to B− remained shorted after removal of one failed MOSFET.
- A continuity indication was observed between two motor phase outputs after that removal. This is not sufficient by itself to identify which semiconductor junctions remain shorted.

## 3. Firmware findings already confirmed in the current branch

All paths below refer to the adaptation directory `trike adaptation/`, not the upstream root `Src/`.

### 3.1 PWM start can re-enable MOE after the explicit clear

In `trike adaptation/Src/setup.c`, `MX_TIM_Init()` clears `TIM_BDTR_MOE` on both timers, then calls `HAL_TIM_PWM_Start()` and `HAL_TIMEx_PWMN_Start()` for all three channels on both timers.

On STM32 advanced-control timers, the HAL start routines enable the main output (MOE). Therefore the preceding MOE clear is not a persistent inhibit. The timer outputs can become enabled during initialization, before the normal application-level motor-enable sequence has completed.

The exact pin waveform and whether this caused damaging current depend on timer channel configuration, gate-driver polarity, actual board routing, and the state of the compare registers. This code defect is confirmed; its role in this hardware failure is not yet proven.

### 3.2 Per-motor FOC fault does not directly gate that motor's hardware PWM

In `trike adaptation/Src/bldc.c`:
- `enableLeftFin` / `enableRightFin` are calculated from the global `enable` and per-motor fault latches.
- Those per-motor flags are passed to the FOC models as `rtU_Left.b_motEna` and `rtU_Right.b_motEna`.
- The physical timer MOE bits are instead set/cleared earlier using only the shared global `enable` and each DC-link current threshold.

Consequently, a channel may be logically disabled at the FOC-model input while its timer's hardware output enable remains asserted whenever global `enable` is true. This is a confirmed safety-architecture defect. The generated model confirms that `b_motEna` disables selected internal control subsystems and forces the control-mode manager toward OPEN mode. However, the model still reaches the common output stage that writes `DC_phaA/B/C`; the exact numerical outputs with motor disabled must be traced through the selected control mode and startup states. Since `b_motEna` does not clear the corresponding timer MOE, internal FOC disable is not a hardware output inhibit.

### 3.3 Startup order

In `trike adaptation/Src/main.c`, initialization proceeds through:
1. `MX_GPIO_Init()`
2. `MX_TIM_Init()`
3. `MX_ADC1_Init()` and `MX_ADC2_Init()`
4. `BLDC_Init()`
5. input initialization and throttle calibration
6. `HAL_ADC_Start()`

Thus PWM timer setup/start occurs before ADC conversions are started and before the main loop can perform the normal motor-enable checks. The global software variable `enable` starts at zero, but that alone does not prevent the HAL start routines from asserting MOE. In addition, the DMA ISR returns immediately for the first 2,000 ADC callbacks while it averages current-sensor offsets; the MOE gating code is below that early return. At 16 kHz this is approximately 125 ms after ADC triggering begins. During that interval the timer MOE state is not corrected by this ISR. The compare registers are initialized to zero and the ISR has not yet written its normal phase compare values, so this window is a confirmed missing software inhibit but **not proof of active phase switching or damaging current**.

## 4. Open questions — required before root-cause conclusion

- Trace the generated FOC model implementation for `b_motEna=0`: exact values assigned to `DC_phaA/B/C` and all relevant state transitions.
- Establish the exact STM32 timer channel mapping, CHx/CHxN polarity, idle states, dead-time and gate-driver input polarity for this PCB revision.
- Determine the first instant at which each timer counter and MOE become active, and the corresponding CCR values.
- Trace exact generated-model phase outputs when `b_motEna=0`, including the OPEN-mode path and initial state values.
- Check whether ADC/DMA interrupt can assert MOE before calibration/enable, and whether the first DMA callback occurs before or after ADC start.
- Trace every write to `enable`, both timer MOE bits, and all six compare registers.
- Determine whether the failed MOSFET location matches the timer/channel implicated by the code path.
- Hardware-side: identify the removed MOSFET position and type; test every remaining MOSFET D-S, G-S and G-D in both polarities; isolate the DC bus short from the phase legs, gate drivers and supply capacitors before reconnecting power.

## 5. Current conclusion

There are at least two confirmed firmware safety defects in the current branch:
1. the MOE inhibit is cleared before HAL PWM start calls that can set MOE again;
2. per-motor FOC fault gating is not mirrored by independent hardware MOE gating.

These defects provide plausible mechanisms for unintended gate activity, including on a motor channel whose motor/Hall harness is disconnected. They do **not**, by themselves, prove the cause of the observed MOSFET failure. Root-cause attribution remains open pending generated-model and PCB-level verification.

**No firmware change or hardware energization is authorized by this incident record.**
