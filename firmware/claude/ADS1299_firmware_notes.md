# ADS1299 Firmware Notes (EEG + EMG)

Checked against the ADS1299 datasheet (SBAS499C, Rev C) and the TI product page for ADS1299IPAGR. Everywhere something was changed from the original notes it's marked **⚠️ Fix**. Notes that only add detail are unmarked.

On the TI product page, Rev C is the current datasheet (covering the ADS1299-4, ADS1299-6 and ADS1299), and no application notes, errata or user guides are listed. The ADS1299IPAGR is listed as ACTIVE but currently out of stock, with TI limiting inventory to evaluation samples, so plan your parts buying around that.

**Fixes that change how your firmware behaves:**
1. Don't check for ID = 0x3E exactly. The revision bits can change between chip revisions, so check `(ID & 0x1F) == 0x1E`.
2. Send SDATAC before reading ID. The chip ignores RREG while it's in RDATAC mode, which is how it powers up.
3. 1 kSPS isn't enough for EMG. The ADC's −3 dB bandwidth is only 0.262 × the data rate, so use 2 kSPS.
4. Don't loop "while DRDY is low." DRDY goes high on the first SCLK edge. Read the frame once per DRDY falling edge.
5. Don't shut down by writing zeros to every register. Several reserved bits must stay 1, so use STOP plus PWDN or STANDBY instead.
6. In referential mode, put a lead-off current on the shared reference from only one channel.
7. Remove the TENS artifact before you filter, not partway through the pipeline. Filters smear the pulses across many samples.
8. Mark each channel's type (EEG/EMG) explicitly in your config instead of inferring it from SRB2. A bipolar EEG channel also has SRB2 off.

---

## Contents

1. [What you can read out + sample-to-voltage conversion](#1-what-you-can-read-out--sample-to-voltage-conversion)
2. [Register map (each register is 8 bits)](#2-register-map-each-register-is-8-bits)
3. [What each register is for](#3-what-each-register-is-for)
4. [Structs](#4-structs)
5. [Functions](#5-functions)
6. [Init sequence](#6-init-sequence)
7. [Data acquisition](#7-data-acquisition)
8. [Exit sequence](#8-exit-sequence)
9. [DSP pipeline (EEG and EMG)](#9-dsp-pipeline-eeg-and-emg)

---

## 1. What you can read out + sample-to-voltage conversion

### Per sample

After DRDY falls, you clock out **27 bytes = 216 bits** (24 status bits + 8 channels × 24 bits). The data come from the output shift register, not from a numbered register.

| Frame bytes | Frame bits | Contents |
|---|---|---|
| Byte 0 | 23:16 | `1100` header (bits 23:20) + LOFF_STATP[7:4] |
| Byte 1 | 15:8 | LOFF_STATP[3:0] + LOFF_STATN[7:4] |
| Byte 2 | 7:0 | LOFF_STATN[3:0] + GPIOD[4:1] (the GPIO register's bits 7:4) |
| 3–5 | | CH1: 24-bit two's complement, MSB first |
| 6–8 | | CH2 |
| 9–11 | | CH3 |
| 12–14 | | CH4 |
| 15–17 | | CH5 |
| 18–20 | | CH6 |
| 21–23 | | CH7 |
| 24–26 | | CH8 |

So each frame gives you:
- **8 channel voltages, each already differential (INxP − INxN).** "INxP" here means whatever the MUX and SRB switches connected to the P side. With SRB2 on, that's the reference.
- **Lead-off flags: one bit per P input and one per N input.** A bit only means something if you enabled that input in LOFF_SENSP or LOFF_SENSN. Otherwise ignore it.
- **GPIO pin levels.** You can use these as a hardware event marker (see the TENS step in the DSP section).

How the frame comes out:
- **Header check:** `(byte0 & 0xF0) == 0xC0`. If it doesn't match, your read is misaligned. Drop the frame and count an error.
- **Powered-down channels** output 0 but keep their place in the frame. The frame is always 27 bytes.
- **Clock edges:** DOUT changes on the SCLK rising edge, MSB first. DRDY goes back high on the first SCLK falling edge.
- **Read deadline:** finish reading before the next frame lands, which is tDR − 4 tCLK. Don't clock during the 4 tCLK update window (tUPDATE) right before DRDY falls.
- **Minimum SCLK:** fSCLK > 216 bits / (tDR − 4 tCLK).

| Data rate | Minimum SCLK |
|---|---|
| 500 SPS | ~110 kHz |
| 2 kSPS | ~435 kHz |
| 16 kSPS | ~3.6 MHz |

### Converting a sample to volts

```
1 LSB = (2 × VREF / Gain) / 2^24  =  (+FS) / 2^23      // VREF = 4.5 V with the internal reference
Full scale (differential) = ±VREF / Gain
V = code × LSB
```

| PGA gain | LSB | Differential full scale |
|---|---|---|
| 1 | 0.536 µV | ±4.5 V |
| 2 | 0.268 µV | ±2.25 V |
| 4 | 0.134 µV | ±1.125 V |
| 6 | 0.0894 µV | ±750 mV |
| 8 | 0.0671 µV | ±562 mV |
| 12 | 0.0447 µV | ±375 mV |
| 24 | 0.0224 µV | ±187.5 mV |

- **Sign-extend first:** convert the 24-bit code to int32 before you multiply, e.g. `code = ((int32_t)((b0<<24)|(b1<<16)|(b2<<8))) >> 8;`
- **Clipping:** inputs beyond full scale clip to **0x7FFFFF (+FS)** and **0x800000 (−FS)**. Treat either value as saturated. That usually means an electrode fell off, a stimulation pulse hit, or the DC offset is too big.
- **⚠️ Fix: VREF.** "VREF = 4.5 V" only holds with the internal reference on. The chip powers up in **external** reference mode, so you must set CONFIG3 bit 7. If you ever use an external reference, put its actual voltage in the formula.
- **⚠️ Fix: SRB2 polarity.** On SRB2 (referential EEG) channels, the electrode is on INxN, so the channel measures REF − electrode. Multiply by −1 during conversion so everything downstream sees normal polarity.

**Conversions for the special MUX modes** (datasheet):
- **Temperature (MUX = 100):** `°C = (reading_µV − 145300) / 490 + 25`. The die heats itself slightly, so it reads a bit high.
- **Supply (MUX = 011, use gain 1):** channels 1, 2 and 5–8 read 0.5 × (AVDD + AVSS). Channels 3–4 read DVDD / 4.
- **Test signal (MUX = 101):** the amplitude is about ±(VREF/2400), roughly 1.875 mV, or twice that. Settings are in CONFIG2.

---

## 2. Register map (each register is 8 bits)

| Addr | Name | R/W | Bit 7 | Bit 6 | Bit 5 | Bit 4 | Bit 3 | Bit 2 | Bit 1 | Bit 0 | Reset |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0x00 | ID | R | REV_ID2 | REV_ID1 | REV_ID0 | 1 | DEV_ID1 (1) | DEV_ID0 (1) | NU_CH1 | NU_CH0 | **xxh** ⚠️ |
| 0x01 | CONFIG1 | R/W | 1 (rsvd) | DAISY_EN | CLK_EN | 1 (rsvd) | 0 (rsvd) | DR2 | DR1 | DR0 | 0x96 |
| 0x02 | CONFIG2 | R/W | 1 (rsvd) | 1 (rsvd) | 0 (rsvd) | INT_CAL | 0 (rsvd) | CAL_AMP | CAL_FREQ1 | CAL_FREQ0 | 0xC0 |
| 0x03 | CONFIG3 | R/W | PD_REFBUF | 1 (rsvd) | 1 (rsvd) | BIAS_MEAS | BIASREF_INT | PD_BIAS | BIAS_LOFF_SENS | BIAS_STAT (R) | 0x60 |
| 0x04 | LOFF | R/W | COMP_TH2 | COMP_TH1 | COMP_TH0 | 0 (rsvd) | ILEAD_OFF1 | ILEAD_OFF0 | FLEAD_OFF1 | FLEAD_OFF0 | 0x00 |
| 0x05 | CH1SET | R/W | PD1 | GAIN1[2] | GAIN1[1] | GAIN1[0] | SRB2 | MUX1[2] | MUX1[1] | MUX1[0] | 0x61 |
| 0x06–0x0C | CH2SET–CH8SET | R/W | same layout as CH1SET | | | | | | | | 0x61 |
| 0x0D | BIAS_SENSP | R/W | BIASP8 | BIASP7 | BIASP6 | BIASP5 | BIASP4 | BIASP3 | BIASP2 | BIASP1 | 0x00 |
| 0x0E | BIAS_SENSN | R/W | BIASN8 | BIASN7 | BIASN6 | BIASN5 | BIASN4 | BIASN3 | BIASN2 | BIASN1 | 0x00 |
| 0x0F | LOFF_SENSP | R/W | LOFFP8 | … | | | | | | LOFFP1 | 0x00 |
| 0x10 | LOFF_SENSN | R/W | LOFFM8 | … | | | | | | LOFFM1 | 0x00 |
| 0x11 | LOFF_FLIP | R/W | LOFF_FLIP8 | … | | | | | | LOFF_FLIP1 | 0x00 |
| 0x12 | LOFF_STATP | R | IN8P_OFF | … | | | | | | IN1P_OFF | 0x00 |
| 0x13 | LOFF_STATN | R | IN8N_OFF | … | | | | | | IN1N_OFF | 0x00 |
| 0x14 | GPIO | R/W | GPIOD4 | GPIOD3 | GPIOD2 | GPIOD1 | GPIOC4 | GPIOC3 | GPIOC2 | GPIOC1 | 0x0F |
| 0x15 | MISC1 | R/W | 0 | 0 | SRB1 | 0 | 0 | 0 | 0 | 0 | 0x00 |
| 0x16 | MISC2 | R/W | reserved, all 0 | | | | | | | | 0x00 |
| 0x17 | CONFIG4 | R/W | 0 | 0 | 0 | 0 | SINGLE_SHOT | 0 | PD_LOFF_COMP | 0 | 0x00 |

**⚠️ Fix: enable bits named "PD".** The datasheet calls these bits PD_REFBUF, PD_BIAS and PD_LOFF_COMP with no bar over the name. Despite the "PD" (power-down) in the names, **1 = enabled and 0 = powered down** for all three.

DAISY_EN works the opposite way to what its name suggests: **0 = daisy-chain mode, 1 = multiple-readback mode.**

Always write the reserved bits with the values shown, because writing 0s there is not safe:
- CONFIG1: bit 7 = 1, bits 4:3 = 10
- CONFIG2: bits 7:5 = 110
- CONFIG3: bits 6:5 = 11

That's why "reference on" is **0xE0**, not 0x80.

### Field values

| Field | Values |
|---|---|
| **DR[2:0] (CONFIG1)** | 000 = 16k, 001 = 8k, 010 = 4k, 011 = 2k, 100 = 1k, 101 = 500, 110 = 250 SPS, **111 = do not use** |
| **GAIN[2:0] (CHnSET)** | 000 = 1, 001 = 2, 010 = 4, 011 = 6, 100 = 8, 101 = 12, 110 = 24, **111 = do not use** |
| **MUX[2:0] (CHnSET)** | 000 = normal electrode, 001 = input shorted, 010 = BIAS measurement (needs BIAS_MEAS = 1), 011 = MVDD supply, 100 = temperature, 101 = test signal, 110 = BIAS_DRP, 111 = BIAS_DRN |
| **CAL_AMP (CONFIG2)** | 0 = 1 × (VREF/2400), 1 = 2 × (VREF/2400) |
| **CAL_FREQ[1:0] (CONFIG2)** | 00 = fCLK/2²¹ (~0.98 Hz), 01 = fCLK/2²⁰ (~1.95 Hz), **10 = do not use**, 11 = DC |
| **COMP_TH[2:0] (LOFF)** | 000 = 95% / 5%, 001 = 92.5 / 7.5, 010 = 90 / 10, 011 = 87.5 / 12.5, 100 = 85 / 15, 101 = 80 / 20, 110 = 75 / 25, 111 = 70 / 30 (positive side / negative side) |
| **ILEAD_OFF[1:0] (LOFF)** | 00 = 6 nA, 01 = 24 nA, 10 = 6 µA, 11 = 24 µA |
| **FLEAD_OFF[1:0] (LOFF)** | 00 = DC, 01 = AC 7.8 Hz, 10 = AC 31.2 Hz, 11 = AC at fDR/4 |
| **GPIOC (GPIO)** | 1 = input, 0 = output. Reset makes all four pins inputs. |

**Common write values:**
- **CONFIG1 = 0x90 | DR**, e.g. 0x93 = 2 kSPS
- **CONFIG3 = 0xE0** (reference on) or **0xEC** (reference + bias amp + internal BIASREF)
- **EEG channel at gain 24 with SRB2 = 0x68**
- **EMG channel at gain 12 = 0x50**
- **Unused channel = 0x81** (powered down, inputs shorted, as TI recommends)

---

## 3. What each register is for

### Identification

**0x00 ID (read-only):** factory-programmed. It holds the revision, the device family and the channel count:
- REV_ID[7:5]: revision, which TI says can change without notice
- bit 4: always 1
- DEV_ID[3:2]: 11 = ADS1299-x
- NU_CH[1:0]: 00 = 4-channel, 01 = 6-channel, 10 = 8-channel

You never write it. **⚠️ Fix:** check `(ID & 0x1F) == 0x1E` (8-channel ADS1299), not the full byte. A matching value at startup tells you SPI works and you have the right part.

### Global configuration (applies to the whole chip)

**0x01 CONFIG1, timing:**
- **DR: the data rate, shared by all 8 channels.** The chip can't run different channels at different rates.
- **CLK_EN:** outputs the internal oscillator on the CLK pin. It only matters when the CLKSEL pin is high (internal clock), and you only need it when another ADS1299 shares the clock.
- **DAISY_EN:** 0 = daisy-chain, 1 = multiple readback. With a single chip it doesn't matter, so leave it 0.
- **Writing CONFIG1 resets the digital filter**, so the next samples go through settling again.

**⚠️ Fix: data rate for EEG and EMG.** The on-chip sinc³ filter's −3 dB point is about **0.262 × fDR**:

| fDR | −3 dB BW | Noise @ gain 24 (µVrms / µVpp) |
|---|---|---|
| 250 | 65 Hz | 0.14 / 0.98 |
| 500 | 131 Hz | 0.20 / 1.39 |
| 1k | 262 Hz | 0.28 / 1.97 |
| **2k** | **524 Hz** | **0.40 / 2.79** |
| 4k | 1048 Hz | 0.56 / 3.94 |

- EEG alone: 250–500 SPS is fine.
- EMG content goes to about 450–500 Hz, so at 1 kSPS the chip itself already attenuates it from 262 Hz up. **For mixed EEG and EMG, use 2 kSPS.** Then digitally decimate the EEG channels, which brings their noise back down.
- Keep the rate as a config parameter and make 2 kSPS the default.

**0x02 CONFIG2, internal test signal:**
- **INT_CAL = 1** generates the test square wave internally. CAL_AMP and CAL_FREQ set its amplitude and frequency (table above).
- Any channel with MUX = 101 then measures it.
- It's for bring-up and self-test only. Write **0xC0** (off) for real recordings, or **0xD0** for test (1×, ~1 Hz).

**0x03 CONFIG3, reference and bias:**
- **PD_REFBUF (bit 7):** 1 turns on the internal 4.5 V reference. The chip **wakes in external reference mode**, so set this first and **wait 150 ms** for the reference to start up.
- **PD_BIAS (bit 2):** 1 turns on the bias drive amplifier.
- **BIASREF_INT (bit 3):** 1 sets the bias amp's target to (AVDD + AVSS)/2, generated internally.
  - The datasheet text says this bit is in CONFIG2 in one place. That's a typo; it's in CONFIG3.
- **BIAS_MEAS (bit 4):** routes BIASIN to any channel whose MUX = 010, measured against BIASREF. Use it for debugging.
- **BIAS_LOFF_SENS (bit 1) / BIAS_STAT (bit 0, read-only, 1 = not connected):** detect whether the bias electrode is connected.
  - **⚠️ Fix:** this check **only works at power-up, while the bias amp is still off.** Run it before setting PD_BIAS (comparators on, threshold from LOFF[7:5]), read BIAS_STAT, then turn the bias amp on.

### Lead-off detection

**0x04 LOFF, how detection works:** this register sets four things:
- **COMP_TH:** the comparator threshold, as a percentage of the supply.
- **ILEAD_OFF:** the excitation current, 6 nA to 24 µA.
- **FLEAD_OFF:** DC or AC excitation.
- These settings apply to every input you enable in 0x0F and 0x10.

**⚠️ Fix: which lead-off mode to use while recording:**
- **AC at 7.8 Hz or 31.2 Hz puts a signal inside your band.** 7.8 Hz sits in theta/alpha, and 31.2 Hz in beta/gamma and the low EMG band. Use AC modes only for a separate electrode-impedance check, not during recording.
- **fDR/4 at 2 kSPS is 500 Hz**, right at the top of your EMG band.
- **During recording, use DC lead-off at 6 nA or 24 nA.** It only adds a small DC offset, which your high-pass filter removes.
- Avoid the µA settings while recording. 6 µA through a 100 kΩ electrode is a 0.6 V offset.

**0x0F LOFF_SENSP / 0x10 LOFF_SENSN, which inputs to check:** one bit per channel input, to monitor that channel's P or N electrode.
- **⚠️ Fix for SRB2 referential EEG:** every SRB2 channel's P input is the same reference electrode. The datasheet says to use **only one lead-off current source on the reference** in a referential montage. Turn on LOFF_SENSN for each EEG electrode, and LOFF_SENSP on **one** SRB2 channel only; that bit then tells you whether the reference is connected.
- EMG bipolar channels: turn on both P and N.

**0x11 LOFF_FLIP, current direction:**
- 0 (default): P pulled to AVDD, N pulled to AVSS.
- 1: flipped, so P goes to AVSS and N to AVDD.
- **⚠️ Fix:** SRB2 operation doesn't require it. It only changes which rail each input gets pulled toward during DC lead-off. Keep it as a parameter, default 0x00. You only need it if a particular electrode arrangement makes the comparator read the wrong way.

**0x12 LOFF_STATP / 0x13 LOFF_STATN (read-only), results:** 1 = electrode off.
- Only valid where the matching SENS bit is 1, so mask them: `loff_p & cfg.loff_sensp`.
- The same bits appear in every data frame's status bytes, so you rarely need to read these registers directly.

### Per-channel setup

**0x05–0x0C CH1SET to CH8SET, one register per channel:**
- **PD:** 1 powers the channel down. TI recommends also setting MUX = 001 (inputs shorted) on a powered-down channel, so write **0x81**. A powered-down channel outputs 0 in the frame.
- **GAIN:** PGA gain from 1 to 24 (111 is invalid). Your firmware stores this value for the volts conversion.
- **SRB2:** 1 closes the switch that connects this channel's **P input** to the SRB2 pin.
  - **EEG referential:** SRB2 = 1, electrode on INxN, invert the result in firmware.
  - **EMG bipolar:** SRB2 = 0.
- **MUX:** chooses what the channel measures: the electrodes, shorted inputs (noise test), bias measurement, supply, temperature, the test signal, or BIAS_DRP/BIAS_DRN.
  - BIAS_DRP/BIAS_DRN turn that electrode into the bias **driver**. Use them only to reroute the bias drive deliberately.
  - For supply measurements, use gain 1.

### Bias drive

**0x0D BIAS_SENSP / 0x0E BIAS_SENSN, what feeds the bias:** one bit per channel input. The chip averages the selected inputs (each through a 220 kΩ resistor), inverts the result, and drives it out of the bias electrode.
- **EEG with SRB2:** select the N inputs, which are the real electrodes.
- **EMG:** select both P and N.
- **Never select a powered-down, unused or floating input.**
- Selecting more inputs increases the bias loop gain. If the bias loop becomes unstable or oscillates, select fewer inputs or change the external feedback RC.
- TI's sample code calls these registers "RLD_SENSP/N", a leftover name from the ADS129x. They're the same registers.

### Miscellaneous

**0x14 GPIO, general-purpose pins:**
- **GPIOC (bits 3:0):** direction. 1 = input, 0 = output. Reset makes all four pins inputs.
- **GPIOD (bits 7:4):** reads the pin levels in either direction. Writes only take effect on outputs.
- Inputs must not float.
- The GPIOD levels appear in every data frame. A trigger line from your stimulator wired into a GPIO input therefore gives you a sample-accurate stimulation marker in your data (see the TENS step below).

**0x15 MISC1, SRB1 (bit 5):** connects the SRB1 pin to all 8 N inputs at once.
- Every channel becomes referential with correct polarity (electrodes on P).
- It's global, so **no bipolar channel can run while it's on.**
- Keep it 0 when mixing EEG and EMG.

**0x16 MISC2:** reserved. Write 0x00.

**0x17 CONFIG4, conversion mode and comparator power:**
- **SINGLE_SHOT (bit 3):** 0 = continuous conversions, 1 = one conversion per START.
  - In single-shot mode, each START resets the filter. That cuts the effective rate by about 4× and makes aliasing worse.
- **PD_LOFF_COMP (bit 1):** 1 turns on the lead-off comparators. Lead-off detection needs them on, so write **0x02** when using DC lead-off and **0x00** when not.

---

## 4. Structs

### Struct for the pins used in the EXG module

```c
typedef struct {
    void    *spi;                  // SPI peripheral handle (mode 1: CPOL=0, CPHA=1, MSB first, 8-bit)
    uint32_t sclk_cfg_hz;          // SCLK for register access (≤ 4 MHz to meet tSDECODE without delays)
    uint32_t sclk_data_hz;         // SCLK for data reads (up to 20 MHz @ DVDD 2.7–3.6 V, 15 MHz @ 1.8 V)
    gpio_t   cs;                   // active low
    gpio_t   drdy;                 // input, active low, falling-edge interrupt
    gpio_t   start;                // hold low if you use the START command instead
    gpio_t   reset_n;              // active low, ≥ 2 tCLK pulse
    gpio_t   pwdn_n;               // active low
    gpio_t   clksel;               // 1 = internal 2.048 MHz oscillator, 0 = external clock on CLK
    float    fclk_hz;              // 2.048e6, used for all tCLK-based delays
} exg_pins_t;
```

### Struct for storing configuration parameters for the EXG module

```c
typedef enum { CH_OFF = 0, CH_EEG, CH_EMG, CH_TEST, CH_SHORTED, CH_TEMP, CH_SUPPLY } ch_type_t;
typedef enum { DR_16K=0, DR_8K, DR_4K, DR_2K, DR_1K, DR_500, DR_250 } exg_dr_t;   // matches DR[2:0]
typedef enum { G1=0, G2, G4, G6, G8, G12, G24 } exg_gain_t;                        // matches GAIN[2:0]

typedef struct {
    ch_type_t  type;       // explicit EEG/EMG/OFF: the DSP picks channels from this, NOT from srb2
    exg_gain_t gain;
    bool       srb2;       // normally derived: EEG referential → 1, EMG bipolar → 0
    uint8_t    mux;        // 0b000 normal, 0b001 shorted, 0b101 test, ...
    bool       bias_p;     // include INxP in bias derivation
    bool       bias_n;     // include INxN in bias derivation
    bool       loff_p, loff_n, loff_flip;
} exg_ch_cfg_t;

typedef struct {
    // CONFIG1
    exg_dr_t data_rate;         // default DR_2K for mixed EEG + EMG
    bool     daisy_en;          // 0 = daisy chain, 1 = multiple readback
    bool     clk_en;
    // CONFIG2
    bool     test_int;          // INT_CAL
    uint8_t  test_amp;          // CAL_AMP 0/1
    uint8_t  test_freq;         // CAL_FREQ 00/01/11
    // CONFIG3
    bool     int_ref;           // PD_REFBUF
    bool     bias_en;           // PD_BIAS
    bool     biasref_int;
    bool     bias_meas;
    bool     bias_loff_check;   // power-up bias electrode check
    // LOFF + CONFIG4
    uint8_t  loff_comp_th;      // COMP_TH[2:0]
    uint8_t  loff_current;      // ILEAD_OFF[1:0]
    uint8_t  loff_freq;         // FLEAD_OFF[1:0], keep 00 (DC) while recording
    bool     loff_comp_en;      // PD_LOFF_COMP
    bool     single_shot;
    // MISC1 + GPIO
    bool     srb1;              // keep false when mixing EEG + EMG
    uint8_t  gpio_dir;          // GPIOC[4:1], 1 = input
    uint8_t  gpio_out;          // GPIOD[4:1]
    // per channel
    exg_ch_cfg_t ch[8];
    // derived at init, used for conversion (do not set by hand)
    float    vref;              // 4.5 with the internal reference
    float    lsb_uv[8];         // (2*vref/gain)/2^24 * 1e6
    int8_t   polarity[8];       // -1 for SRB2 channels, +1 otherwise
    uint8_t  reg_shadow[0x18];  // every value written, for readback verification
} exg_cfg_t;
```

### Struct for storing configuration parameters for DSP processing (common for EEG and EMG)

You make one instance for EEG and one for EMG, both of the same type.

```c
typedef enum { REREF_NONE=0, REREF_CAR, REREF_CHAN_AVG, REREF_BIPOLAR_PAIRS } reref_t;
typedef enum { Z_NONE=0, Z_CALIBRATION, Z_RUNNING } zscore_mode_t;

typedef struct {
    float    fs_in;                 // = ADC data rate
    uint16_t decim;                 // EEG: e.g. 8 (2k → 250 Hz); EMG: 1
    // filters (coefficients designed at init from these values)
    float    hp_hz;    uint8_t hp_order;     // EEG ~0.5–1 Hz, EMG ~20 Hz
    float    lp_hz;    uint8_t lp_order;     // EEG ~40–100 Hz, EMG ~450 Hz
    float    notch_hz;                       // 60 (US) or 50
    float    notch_q;                        // ~30
    uint8_t  notch_harmonics;                // EEG 1; EMG 3 (60/120/180)
    // bad channels
    float    flat_std_uv;                    // below this = flat/dead
    float    max_std_uv;                     // above this = noisy
    float    max_clip_frac;                  // fraction of clipped samples allowed
    bool     use_loff_bits;
    // re-referencing
    reref_t  reref;
    uint8_t  reref_mask;                     // channels used for CHAN_AVG
    uint8_t  bip_pairs[4][2];                // for BIPOLAR_PAIRS
    // TENS (placeholder)
    bool     tens_en;
    uint8_t  tens_gpio_bit;                  // GPIO input wired to the stim trigger
    float    tens_blank_pre_ms, tens_blank_post_ms;
    // gross rejection
    float    reject_abs_uv;                  // EEG ~100–150 µV; EMG in mV
    float    reject_p2p_uv;
    // windowing
    float    win_s, hop_s;                   // EEG 1–2 s / 0.25–0.5 s; EMG 0.1–0.25 s / 0.025–0.05 s
    bool     hann;                           // window function for spectral features
    float    baseline_s;                     // 0 = no baseline correction
    // EMG only
    bool     envelope_en;  float envelope_lp_hz;   // rectify + LPF ~5–10 Hz, or RMS
    // normalization
    zscore_mode_t zmode;
    float    z_mean[8], z_std[8];            // from a calibration recording
} dsp_cfg_t;
```

### Struct for storing the output data from the EXG module

```c
typedef struct {            // SPSC ring buffer; size must be a power of 2 so the index can be masked
    float   *buf;
    uint32_t mask;          // size - 1
    volatile uint32_t head; // written by the ISR/DMA side
    volatile uint32_t tail; // written by the DSP side
} ring_f32_t;

typedef struct {
    uint32_t idx;           // sample counter, so frames can be aligned with DSP output
    uint8_t  loff_p, loff_n;
    uint8_t  gpio;          // GPIOD[4:1]
    uint8_t  clip_mask;     // bit n = channel n saturated in this sample
} exg_status_t;

typedef struct {
    ring_f32_t   ch[8];     // µV, polarity already corrected, one ring per channel
    exg_status_t *status;   // parallel ring, same size and index as ch[]
    uint32_t     sample_count;
    uint32_t     overruns;  // DSP didn't keep up
    uint32_t     bad_headers;
} exg_out_t;
```

### Struct for storing the processed data from DSP (common for EEG and EMG)

```c
typedef struct {
    ring_f32_t ch[8];          // processed samples per channel
    float      fs_out[8];      // ⚠️ EEG rings run at fs/decim, EMG at fs
    uint32_t   first_idx[8];   // raw sample index of the first output sample, for time alignment
    uint8_t    bad_mask;       // channels currently marked bad
    uint8_t    window_reject;  // channels whose latest window failed gross rejection
} dsp_out_t;
```

---

## 5. Functions

```c
// low level
void     exg_cmd(uint8_t op);                                // single-byte command + 4 tCLK wait
uint8_t  exg_rreg(uint8_t addr);
void     exg_rregs(uint8_t addr, uint8_t *dst, uint8_t n);
void     exg_wreg(uint8_t addr, uint8_t val);                // also updates reg_shadow
bool     exg_verify(const exg_cfg_t *c);                     // read back + compare with shadow

// lifecycle
int      exg_init(exg_pins_t *p, exg_cfg_t *c);
int      exg_set_channel(exg_cfg_t *c, int ch, const exg_ch_cfg_t *cc);  // SDATAC → write → RDATAC
int      exg_start(void);       // START + RDATAC
void     exg_drdy_isr(void);    // kicks the 27-byte DMA read
void     exg_parse_frame(const uint8_t f[27], exg_cfg_t *c, exg_out_t *o);
void     exg_stop(void);
void     exg_shutdown(bool full_powerdown);

// DSP: separate EEG and EMG entry points, same cfg type
void     dsp_init(dsp_cfg_t *eeg, dsp_cfg_t *emg, const exg_cfg_t *c);
void     dsp_process_eeg(exg_out_t *in, const exg_cfg_t *c, dsp_cfg_t *cfg, dsp_out_t *out);
void     dsp_process_emg(exg_out_t *in, const exg_cfg_t *c, dsp_cfg_t *cfg, dsp_out_t *out);
```

### SPI command opcodes

| Command | Byte | Notes |
|---|---|---|
| WAKEUP | 0x02 | Exit standby. Wait 4 tCLK before the next command. |
| STANDBY | 0x04 | Everything off except the reference. Send only WAKEUP afterward. |
| RESET | 0x06 | Registers to defaults. Needs 18 tCLK; send nothing during that time. |
| START | 0x08 | Start conversions (hold the START pin low when using this). |
| STOP | 0x0A | Stop after the current conversion finishes. |
| RDATAC | 0x10 | Read-data-continuous mode (the power-up default). |
| SDATAC | 0x11 | Leave RDATAC. Required before any RREG/WREG. |
| RDATA | 0x12 | Read one frame on demand. |
| RREG | 0x20 \| addr, then (n − 1) | Read n registers starting at addr. |
| WREG | 0x40 \| addr, then (n − 1), then data | Write n registers starting at addr. |

---

## 6. Init sequence

**SPI setup and delays.** This is all from the datasheet timing tables.
- **SPI format:** mode 1 (CPOL = 0, CPHA = 1), MSB first, 8-bit. Data shift in on the SCLK falling edge and out on the rising edge.
- **CS:** keep it low for the whole command. After the last SCLK, wait **≥ 4 tCLK (~2 µs)** before raising CS. Keep CS high for **≥ 2 tCLK** between transactions.
- **tSDECODE:** every byte of a multi-byte command (RREG/WREG) needs **4 tCLK = 1.96 µs** to decode before the next byte. Either run register traffic at ≤ 4 MHz, where one byte takes ≥ 2 µs and no extra delay is needed, or insert a ~2 µs gap between bytes at higher SCLK.
- **Send complete bytes.** A partial byte leaves the interface in an unknown state, and only raising CS recovers it.
- **Decode timing:** system commands are decoded on the 7th SCLK falling edge, RREG/WREG on the 8th.

**Sequence:**

0. **Before the supplies come up, hold every digital input low:** PWDN, RESET, START, CS and CLK. Then set CLKSEL = 1 for the internal oscillator.
1. **Supplies stable → PWDN = 1, RESET = 1 → wait tPOR = 2¹⁸ tCLK (~128 ms).** Also wait for VCAP1 to pass 1.1 V, whichever takes longer; just use ≥ 200 ms. With an external clock, tPOR only starts once CLK is running.
2. **Reset pulse:** RESET low for ≥ 2 tCLK (use 10 µs), then high, then wait **18 tCLK** (use 20 µs). Alternatively send the RESET command 0x06.
3. **⚠️ Fix: send SDATAC (0x11) before anything else.** The chip wakes in RDATAC mode, where it ignores RREG.
4. **Check the ID register (read-only):** `(id & 0x1F) == 0x1E`. If it fails, stop with an SPI or part error.
5. **CONFIG3 = 0xE0** (internal reference on), then **wait 150 ms** for the reference to settle.
   - Optional bias electrode check: set CONFIG3 = 0xEA (bias amp off, BIAS_LOFF_SENS on), set the LOFF threshold, set CONFIG4 = 0x02, read BIAS_STAT, then continue.
6. **Set CONFIG1 and CONFIG3 (settings common to all channels):** CONFIG1 = 0x90 | DR (+ CLK_EN / DAISY_EN). CONFIG2 = 0xC0 (test signal off). The bias bits of CONFIG3 are written in step 11, after BIAS_SENS.
7. **MISC1 = 0x00:** SRB1 off. ⚠️ Moved earlier than in the original list, so that SRB1 is never on while you set up the channels.
8. **LOFF:** threshold and current, DC mode.
9. **LOFF_FLIP:** optional, default 0x00 (see the register notes).
10. **CH1SET to CH8SET:** write each channel separately, with separate parameters per channel.
    - **Power-down:** unused channels get **0x81**.
    - **Gain:** 1–24. Store the value so you can convert samples to volts: `lsb_uv[n] = 2*vref/gain/16777216*1e6`.
    - **SRB2:** on for EEG channels, off for EMG channels. Also set `polarity[n] = -1` for SRB2 channels.
    - **MUX:** 000 so the channel reads the electrodes. Make it a parameter so self-tests can use 001 or 101.
11. **BIAS_SENSP and BIAS_SENSN:** select only active channels' real electrode inputs. EEG: N inputs. EMG: P and N. Never select powered-down channels. Then write **CONFIG3 = 0xEC** to turn the bias amp on with the internal BIASREF.
12. **LOFF_SENSP, LOFF_SENSN and CONFIG4 = 0x02** if lead-off is used. Remember: only one SRB2 channel gets its P bit.
13. **GPIO:** set the direction; inputs must be driven.
14. **Read back every register and compare** with `reg_shadow`. When comparing, mask out CONFIG3 bit 0 and the GPIOD bits of input pins.
15. **START** (pin high, or the 0x08 command with the pin held low) and then **RDATAC (0x10)**.
    - The first DRDY arrives after tSETTLE: 4105 tCLK ≈ 2 ms at 2 kSPS.
    - Throw away the first ~4 frames, plus however long your high-pass filter takes to settle.

**Every value written comes from the config struct, so nothing is hard-coded.** That includes the sampling rate. Use 2 kSPS by default for mixed recording: the needed bandwidth must be below 0.262 × fDR, and EMG needs about 450–500 Hz.

**To change a channel at runtime:** SDATAC → WREG → (CONFIG1 changes reset the filter) → RDATAC. Discard frames until the data have settled again.

**Settling time after START (tSETTLE):**

| DR[2:0] | Data rate | tSETTLE (tCLK) | ≈ time @ 2.048 MHz |
|---|---|---|---|
| 000 | 16 kSPS | 521 | 0.25 ms |
| 001 | 8 kSPS | 1033 | 0.50 ms |
| 010 | 4 kSPS | 2057 | 1.0 ms |
| 011 | 2 kSPS | 4105 | 2.0 ms |
| 100 | 1 kSPS | 8201 | 4.0 ms |
| 101 | 500 SPS | 16393 | 8.0 ms |
| 110 | 250 SPS | 32777 | 16.0 ms |

After a step change in the input, the filter needs 3 × tDR to settle; the fourth DRDY gives settled data.

---

## 7. Data acquisition

1. **Wait for the DRDY falling edge with an interrupt.**
   - **⚠️ Fix:** don't loop "while DRDY is low." DRDY goes back high on the first SCLK falling edge, so the loop ends after one byte.
   - Read exactly one frame per falling edge. Don't start reading inside the 4 tCLK window right before DRDY.
2. **Read out the 27 bytes in the ISR, preferably by DMA:** CS low, clock 27 bytes while sending **0x00** on DIN, wait ≥ 4 tCLK, CS high.
   - **⚠️ Fix:** DIN must be 0x00 (NOP) for the whole read. The chip watches DIN while it shifts data out, so a stray 0x11 would stop RDATAC and a stray 0x0A would stop conversions.
3. **Parse** the frame using the frame table:

   ```c
   if ((f[0] & 0xF0) != 0xC0) { out->bad_headers++; return; }
   st.loff_p = (uint8_t)((f[0] << 4) | (f[1] >> 4));
   st.loff_n = (uint8_t)((f[1] << 4) | (f[2] >> 4));
   st.gpio   = f[2] & 0x0F;
   for (int n = 0; n < 8; n++) {
       const uint8_t *b = &f[3 + 3*n];
       int32_t code = ((int32_t)((b[0]<<24) | (b[1]<<16) | (b[2]<<8))) >> 8;  // sign extend
       if (code == 0x7FFFFF || code == (int32_t)0xFF800000) st.clip_mask |= 1u << n;
       float uv = (float)code * c->lsb_uv[n] * c->polarity[n];
       ring_push(&out->ch[n], uv);
   }
   ```

4. **Convert the samples to voltage** with the conversion formula: `code × lsb_uv[n] × polarity[n]`.
5. **Output the 8 channel values into the data output struct.** **⚠️ Fix:** the sign-extended **int32 is the raw code, not a voltage**. Store the voltage as **float µV**. A float32 has a 24-bit mantissa, which matches the ADC's resolution. Int32 nV would overflow at low gains, because ±4.5 V is ±4.5e9 nV.
6. **Store it in 8 separate ring buffers.** Make the buffer size configurable and a power of 2, plus one status ring with the same index.
   - The ISR/DMA side writes and the DSP task reads, so the buffers are lock-free with one producer and one consumer.
   - Size them for at least 2–3 DSP windows. For example, 2 kSPS × 2 s = 4096 samples.
   - Count overruns instead of blocking.
   - At high rates, do only the DMA in the ISR, and parse in a deferred task.

---

## 8. Exit sequence

**⚠️ Fix:** writing zeros ("null data") to every register is wrong. Reserved bits must keep their values: CONFIG1 bits 7 and 4 = 1, CONFIG2 bits 7:6 = 1, CONFIG3 bits 6:5 = 1. Also, CONFIG1 = 0x00 would set DR = 000, which is 16 kSPS. Shut down like this instead:

1. Disable the DRDY interrupt and stop the DMA.
2. **SDATAC (0x11)**, so registers can be written.
3. **STOP (0x0A)** or START pin low. The conversion in progress finishes, and nothing new starts.
4. **Stop injecting current into the person:** LOFF_SENSP = LOFF_SENSN = 0x00 and CONFIG4 = 0x00. Then CONFIG3 = 0x60, which turns off the bias drive and the reference buffer.
5. Optionally set every CHnSET to 0x81.
6. Then pick one:
   - **Full off:** PWDN pin low, about 10 µW. Waking up needs the whole init sequence again, including the 150 ms reference settle. With an external clock, stop the clock too.
   - **Quick pause:** **STANDBY (0x04)**, about 5.1 mW, with the reference kept on. Send nothing except **WAKEUP (0x02)** afterward, then wait 4 tCLK before the next command.
   - **Defaults:** the RESET command (0x06) returns every register to its default, if you want a known state before power-down.
7. Free or clear the ring buffers.

---

## 9. DSP pipeline (EEG and EMG)

**Which channels each function processes:**
- **⚠️ Fix:** decide which channels are EEG and which are EMG from `cfg.ch[n].type`, not from SRB2. SRB2 = 0 could also be a bipolar EEG channel in a sequential montage.
- **Separate functions for EEG and EMG.** The two can't share one run because they use different rates, filters, re-referencing and features.
- Both functions use the same `dsp_cfg_t` type with different instances.

**⚠️ Fix: recommended order.** The original steps stay, but some move. The reasons follow the table.

| # | EEG (`dsp_process_eeg`) | EMG (`dsp_process_emg`) |
|---|---|---|
| 0 | Input: µV, polarity already corrected | same |
| 1 | **TENS artifact removal** (placeholder) | same |
| 2 | DC offset / high-pass (0.5–1 Hz) | high-pass ~20 Hz (also removes motion artifact) |
| 3 | Notch 60 Hz (or 50) | notch 60 + 120 + 180 Hz |
| 4 | Anti-alias low-pass + downsample (2k → 250 or 500) | low-pass ~450 Hz, no downsampling |
| 5 | Low-pass at a settable frequency (40–100 Hz) at the new rate | — (done in step 4) |
| 6 | Bad channel detection → removal | same |
| 7 | Re-referencing | usually none (hardware bipolar) |
| 8 | Gross threshold rejection | same, with thresholds in mV |
| 9 | Sliding window + baseline correction | same, plus rectify → envelope (RMS or LPF 5–10 Hz) |
| 10 | Z-score normalization | same |
| → | Band-power features (Welch on Hann-windowed segments) | RMS, MAV, envelope, median frequency |

**Why the order changed:**
- **TENS removal moves to the start.** IIR filters smear a stimulation pulse across tens to hundreds of milliseconds, so blank or subtract it while it's still sharp.
- **Bad-channel detection moves after filtering.** A raw electrode's DC offset of tens of mV dominates variance and makes every channel look "noisy." The one thing that matters is doing it **before** re-referencing, so that CAR excludes bad channels.

### Notes per step

**Bad channel rejection → removal.** Flag a channel if any of these hold:
- the lead-off bit is set (masked by the SENS bits)
- the clipped fraction is above `max_clip_frac` (codes 7FFFFF or 800000)
- std < `flat_std_uv` (dead or flat)
- std > `max_std_uv`
- line-noise power is very high (measure it before the notch, in a side branch)

Removal means excluding the channel from re-referencing and features and setting its bit in `bad_mask`. Interpolation would need electrode positions, which is overkill for 8 channels.

**Re-referencing.** Options:
- **NONE:** keep the hardware SRB2 reference.
- **CAR:** common average of the good EEG channels.
  - CAR works poorly with fewer than ~16 channels; with 4–8 it subtracts real brain signal.
- **CHAN_AVG:** subtract the average of chosen channels, e.g. linked mastoids.
- **BIPOLAR_PAIRS:** chA − chB.
- **EMG:** normally NONE, because it's already bipolar in hardware. BIPOLAR_PAIRS works if you ever record EMG monopolar.

**DC offset and linear or baseline detrending.**
- **Streaming:** the high-pass filter removes DC.
- **Linear detrend:** only per epoch or window, offline or for an ERP. A causal stream can't be linearly detrended.

**Anti-aliasing and downsampling.** **⚠️ Fix:** the ADC's sample rate doesn't protect a digital downsample.
- The ADC's sinc³ filter handles aliasing at the ADC, provided you chose fDR high enough (data-rate section). Its pass band also repeats at multiples of fMOD = 1.024 MHz, which your analog input RC filters handle.
- When **you** downsample digitally, you must low-pass first, below about 0.4 × the new rate: under ~100 Hz before dropping to 250 Hz. Otherwise EMG and line harmonics alias into the EEG band; that's the "wagon wheel" effect.
- Use a polyphase FIR or a CIC + FIR decimator, or simply an IIR LPF followed by keeping every Nth sample.

**High-pass and low-pass at a settable frequency:**
- **Streaming:** cascaded biquads (Butterworth, order 2–4, direct form II transposed), each channel with its own filter state.
- **Coefficients:** compute them at init from the cutoffs in the config (RBJ cookbook / bilinear transform), so changing a cutoff is just changing the config.
- **Zero-phase filtfilt** only works offline.

**Notch filter at 60 Hz or 50 Hz (frequency selectable):** a biquad notch with Q ≈ 30. Add harmonics for EMG.

**TENS artifact removal (placeholder):**

```c
// TODO TENS: wire the stimulator trigger into a GPIO input (GPIOC bit = 1).
// It then shows up in every frame's status (exg_status_t.gpio), giving the
// stimulation onset to the exact sample.
// Plan: blank/interpolate from -tens_blank_pre_ms to +tens_blank_post_ms around each onset,
// or template-subtract. Also treat clip_mask samples near an onset as artifact.
// MUST run before any IIR filtering.
```

**Gross threshold rejection (threshold is set):**
- Check each window: |x| > `reject_abs_uv` or peak-to-peak > `reject_p2p_uv`.
- **Mark** the window rejected in `window_reject`. Don't zero the data, because zeros would distort features and filter state.

**Sliding window / windowing and baseline correction:**
- **Window and hop sizes:** EEG uses 1–2 s windows with a 0.25–0.5 s hop. EMG uses 100–250 ms windows with a 25–50 ms hop.
- **Spectral features:** apply a Hann window first.
- **Baseline correction:** subtract the mean of a pre-event baseline period. Only applies to event-related analysis, so leave `baseline_s = 0` for continuous features.

**Z-score normalization.** **⚠️ Fix:** use the mean and std from a calibration or resting recording (`Z_CALIBRATION`), or a slow running estimate (`Z_RUNNING`).
- Don't z-score each window by its own stats. That removes exactly the amplitude and power changes you're trying to detect.
- Usually apply it to the **features** (band powers, RMS), not the raw samples.

**All of these processes are parameterized** and stored in the DSP config struct (`dsp_cfg_t`), one instance per function.

**Outputting the processed data:**
- It goes into `dsp_out_t`: 8 ring buffers with a settable size, one per channel.
- **⚠️ Fix:** EEG rings fill at fs/decim and EMG rings at full fs. Store `fs_out[n]` and `first_idx[n]` so you can line both up in time, and with the GPIO and lead-off status, later.

---

*Source: TI ADS1299-x datasheet SBAS499C (Rev C, January 2017) and the TI ADS1299IPAGR product page.*
