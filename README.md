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

Code from the run: [results/cam3/README.md](results/cam3/README.md).

#### Bluetooth and WiFi Chips (shoutout + credit to Dawson for idea)

![Radio Chip](pictures/radio-chip.avif)

I wanted to see: (1) if it could recreate our code-on-bt lab (2) if it could extend our capabilities on the bt chip to actually use the bt hardware (3) if it could also do code-on-wifi (4) if it could utilize wifi hardware with no vendor firmware.

It managed to achieve all goals (across several days), and now we have access to two radios which we can use however we want. Some cool stuff:
- no need for NRF to communicate between PI's, we can use wifi radio with our own custom protocol
- could even try doing motion sensing with this

Code from the run: [results/bt/README.md](results/bt/README.md).





