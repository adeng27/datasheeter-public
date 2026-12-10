# datasheeter

- Credit to Dawson for building this first and motivating me to try it out.

GOAL: I ask a question about undocumented hardware -> datasheeter answers it

## Design

The actual reverse-engineering agent is structured as:
1. Decompose target hardware / goal into relevant components
2. Find all online sources which mention or have similar hardware to the target
    - Also search through past datasheeter runs for anything helpful
3. Break down sources into testable facts and questions.
4. Design a test ladder, i.e. ordered plan of bring-up steps
5. For each step, we spawn an implementation agent which will writes tests, records observations, confirms or denies facts, answers questions, spawns further research, etc.
    - Tests run one by one on the Pi through a hardware broker.
    - Power cycles the pi using TY's HUGE board.
6. Review results, repeat until goal is met or until all options exhausted.

Run `open map.html` (on MacOS or whatever equivalent) to see a much more in-depth, interactive view of current datasheeter system.

---

For now it is a very naive approach which takes a while, costs lots of tokens, but hasn't failed me yet in solving something.

---

## Results

#### [Raspberry Pi Camera Module 3](https://www.raspberrypi.com/products/camera-module-3/) (shoutout + credit to Dawson for idea)

![Raspberry Pi Camera Module 3](pictures/cam3.webp)

My motivation for this agent. I bought this pos for CS231N and 240LX (so our phone could have a camera), but turns out it doesn't have a datasheet so couldn't get it running bare metal (lowk skill issue).

I took revenge this quarter and after a whole day of running, the agent sniped me with this picture:

![Camera Snipe](pictures/cam3-snipe.png)

Code from the run: [results/cam3](results/cam3).

#### Bluetooth and WiFi Chips (shoutout + credit to Dawson for idea)

![Radio Chip](pictures/radio-chip.avif)

I wanted to see: (1) if it could recreate our code-on-bt lab (2) if it could extend our capabilities on the bt chip to actually use the bt hardware (3) if it could also do code-on-wifi (4) if it could utilize wifi hardware with no vendor firmware.

It managed to achieve all goals (across several days), and now we have access to two radios which we can use however we want. Some cool stuff:
- no need for NRF to communicate between PI's, we can use wifi radio with our own custom protocol
- could even try doing motion sensing with this

Code from the run: [results/bt](results/bt) and [results/wifi](results/wifi).

#### H.264 Video Codec (BCM2835 hardware encoder/decoder)

![H.264 frames](pictures/h264.jpeg)

The Pi's GPU has a hardware H.264 block, but normally only the closed GPU firmware talks to it, through MMAL/OpenMAX. I wanted to see if datasheeter could drive it from our own bare-metal code with no firmware codec service involved.

The goals, in order:
1. Find the codec's registers and power/clock it up.
2. Run our own code on the GPU's VPU core.
3. Encode one frame, then a 6-frame clip (1 I-frame + 5 P-frames).
4. Decode one frame, then a 6-frame clip, matching ffmpeg byte for byte.
5. Replace the codec's built-in microcode with our own.

The 5th goal turned out to matter. Inside the codec is a small sequencer (the "VCE") that runs microcode the firmware loads into it. At first the run used the firmware's own VCE programs, extracted as data. Then I added goals to reverse-engineer the VCE's instruction set (single-stepping the programs, probing each unknown opcode) and write our own VCE programs.

It achieved every goal over about a week:
- The frames above are our encoder's output: the Pi generates a moving box and a frame counter, the codec hardware encodes them, and ffmpeg decodes them on the laptop.
- Decode is bit-exact with ffmpeg.
- The encoder and decoder both run on VCE programs assembled from our own source. The one leftover: the firmware's encoder data table is still loaded, because our program uses it as an address lookup table.
- Side effect: we now have a partial VCE instruction set doc and an assembler/disassembler for it, which didn't exist before.

Fun note:
- Since we know the instruciton set for VCE, now we have another CPU we can use.

Code from the run: [results/h264](results/h264)

#### Image Signal Processor (ISP)

![ISP output](pictures/isp.jpg)

The ISP is the hardware that turns raw camera sensor data (Bayer) into normal YUV images. Datasheeter got us to the point where ISP reads image, demosaics and color-converts it, and writes YUV back to RAM. It started from everything the h264 run learned (power, DMA, VPU tricks).

Goals:
1. Find the ISP's registers and the setup it needs to read from and write to RAM.
2. Convert one synthetic Bayer frame to YUV, checked numerically against a reference computed independently.
3. Turn that into a reusable driver: 5 different frames, 2 image sizes, and the same output after a full power cycle.

It achieved all three in about a week. The pictures above are 5 sequential frames from the driver (color patches + luma ramp + a moving red box), all processed by the ISP hardware.

Code from the run: [results/isp](results/isp)

#### SDRAM Address Map (BCM2835 memory controller + LPDDR2) (shoutout + credit to Agniv for idea)

![sdram](pictures/rowhammer.webp)

For the rowhammer lab we needed to know which physical address bits pick the DRAM bank, row and column. The Pi doesn't document this, so the lab's map was found by trying strides until bits flipped. Agniv wrote: "If you can describe the full address map that would be sick! This was reversed with claude by varying the stride until there were flips at all, which feels kind of bullshit." and i figured i could run datasheeter on it.

Fun stuff:
- **Chip identified:** the run read the LPDDR2 mode registers directly. It's a Nanya 4 Gb x32 die (8 banks × 16K rows × 1K columns × 4 B = 512 MB), not the Elpida part the community says the Zero W uses. So i guess boards ship with more than one vendor's die.

- **Measure map** by flipping bits and measuring timings. VPU code times pairs of DRAM loads that skip the cache
```
  addr: [ ........ row ........ | bank | ...... column ...... ]
         31                  15  14  12 11                   0
             32 KB row stride      8 banks      4 KB page
```

Code from the run: [results/sdram](results/sdram)

#### Hardware Random Number Generator (BCM2835 RNG) (shoutout and credit to Tianle for idea)

![luck](pictures/rng.jpg)

TY mentioned there was undocumented RNG on the pi at the end of the SE050 lab, so... datasheeter.

Goals:
1. Find the register block and write the smallest possible bare-metal reader.
2. Map every bit of every register (what's writable, what each field actually does), with one program that retests every field and prints PASS/FAIL.
3. Measure startup time, output rate and FIFO behavior.
4. Write the full datasheet, plus statistics on 9 MB of captured output.

- **The minimal reader is one write.** `CTRL = 1`, then poll `STATUS` for a word count and read `DATA`. The first word takes ~0.92 s; after that you get ~25.8k words/s.
- **The Linux driver's "warm-up" value works backwards from how it's described.** The count goes *up* to `0xFFFFF` before the first word, so writing a bigger number means a *shorter* wait. Write `0xFFFFF` and the first word comes in ~37 µs instead of ~1 s.
- **The FIFO is only 4 words deep.** Reading `DATA` when it's empty doesn't stall or fault: it silently hands you a stale repeated value. So always check the count first.
- **Hidden rate controls:** one bit (`RBG2X`) doubles the output rate (~51.5k words/s), and an undocumented bypass clock with a divider can push it to ~280k words/s.
- **The official docs are wrong about which bits are reserved:** the RPi spec calls `CTRL` bits 31:2 reserved, but bits 27:8 and 5:4 are writable. Two of those 6-bit fields (they look like "oscillator disable" bits) do nothing visible at all.
- **The output looks random:** bit balance, byte frequencies, runs and compressibility over 9 MB all match a uniform reference.

Code from the run: [results/rng](results/rng)

#### Currently: when does a peripheral store actually take effect on RPI zero w?

---

Note: AI assistance was used to help draft this README, as I didn't plan on reading hundreds of AI generated files myself. All code is written by AI