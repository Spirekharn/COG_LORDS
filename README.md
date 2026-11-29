# FireLine Bot: A Line-Following Firefighting Robot

**Team COG LORDS** · Department of CSE, University of Asia Pacific
Supervised by **Dr. Nazmun Nahid**, Assistant Professor, CSE, UAP

> Follows the line, finds the fire, puts it out.

**Demo video:** https://drive.google.com/file/d/1Az6VGK2uyGLZ855l-5Fahzxp7pE5ywIN/view?usp=sharing

FireLine Bot patrols a black line taped on the floor. An Arduino UNO steers it with PID control using a 5-channel IR array. Three IR flame sensors (left, centre, right) watch the route while it drives. A flame counts only after 4 readings in a row (20 ms). The robot then brakes, turns an SG90 servo nozzle toward the flame and pumps water while the nozzle sweeps ±15°. It sprays until no flame is seen for 1 s, checks again with the pump off, and tries up to 3 times before it goes back to the line.

## Project files

| File | What it is |
|------|------------|
| [`COG_LORDS_Final_Report.pdf`](COG_LORDS_Final_Report.pdf) | Final report |
| [`FireLineBot_Final_Video.mp4`](FireLineBot_Final_Video.mp4) | Demo video · [watch on Google Drive](https://drive.google.com/file/d/1Az6VGK2uyGLZ855l-5Fahzxp7pE5ywIN/view?usp=sharing) |
| [`Source_Code.pdf`](Source_Code.pdf) | Full source code as PDF |
| [`FireLineBot/FireLineBot.ino`](FireLineBot/FireLineBot.ino) | Arduino sketch (open this folder in the Arduino IDE) |
| `23101119_Jannatul_FireLineBot.pptx` | Final presentation: Jannatul Ferdoushi Islam |
| `23101119_Jannatul_FireLineBot_Survey_Gantt.pptx` | Survey and Gantt slides: Jannatul Ferdoushi Islam |
| `23101124_Swagoto_FireLineBot.pptx` | Final presentation: Swagoto Utsab Singha Roy |
| `23101132_Lamiya_FireLineBot.pptx` | Final presentation: Lamiya Zaman |
| `23101153_Riya_FireLineBot.pptx` | Final presentation: Riya Mone |
| [`Hardware/`](Hardware/) | Circuit diagram, embedded system diagram, robot photos, `budget.csv` |
| [`Survey/`](Survey/) | Stakeholder survey: questions, results and Google Forms charts |
| [`Research_Papers/`](Research_Papers/) | Papers used in the literature review |
| [`Report_Source/`](Report_Source/) | LaTeX source of the report (Overleaf) |

## Survey

Stakeholder needs survey, 30 responses: [Google Form](https://docs.google.com/forms/d/e/1FAIpQLSfVo2v2iIApgADk3yUr4nq9GL8xV-0vlU6bOV_e7JSv2beSFA/viewform) · results in [`Survey/Stakeholder_Survey.md`](Survey/Stakeholder_Survey.md)

## Team

| Reg. ID  | Name                     | Contribution (from the final presentation) |
|----------|--------------------------|-----------|
| 23101119 | Jannatul Ferdoushi Islam | Project manager; stakeholder survey design and analysis; literature review of three papers; problem statement; objectives; hardware and budget summary; 12-week Gantt chart |
| 23101124 | Swagoto Utsab Singha Roy | Workflow diagram; pseudocode; the entire robot code; three key code snippets explained; live demo video |
| 23101132 | Lamiya Zaman             | Track, flame, spray and heat tests; comparison with two published papers; survey questions and Google Form survey; embedded system diagram |
| 23101153 | Riya Mone                | Hardware components; hardware layout; circuit diagram; budget; hardware and budget Gantt chart |

## Hardware

| Part | Qty | Pins / notes |
|------|-----|-------|
| Arduino UNO (lab-provided) | 1 | Main controller |
| 5-channel IR line sensor array (HW-871) | 1 | S1–S5 → A0–A4 |
| IR flame sensor module | 3 | D2 (left), D4 (centre), D7 (right) |
| MX1508 (mini L298N) dual motor driver | 1 | Left D3/D11, right D6/D5 |
| N20 gear motor + wheel | 2 | Differential drive |
| SG90 micro servo | 1 | Nozzle, D12 |
| Mini water pump + IRFZ44N MOSFET + flyback diode | 1 | Gate on D8 through 200 Ω |
| 18650 cells (3S) + holder + SPST switch | 3 | 11.1–12.6 V → UNO VIN |
| LM2596 buck converter | 1 | ~6 V rail for driver, servo and pump |

**Purchased cost: Tk 2,726** (see [`Hardware/budget.csv`](Hardware/budget.csv)).

> The mini motor driver is rated for 10 V. Feed it from the LM2596 output, never straight from the battery.

## Running the code

1. Install the [Arduino IDE](https://www.arduino.cc/en/software). `Servo.h` comes with it.
2. Open `FireLineBot/FireLineBot.ino`, select **Arduino Uno**, and upload.
3. Open the Serial Monitor at **115200 baud**. The robot starts after a 3 s countdown (LED blinks).

Compiled with Arduino AVR core 1.8.8, it uses 11,530 bytes of flash (35%) and 341 bytes of RAM, with no compiler warnings.

| Command | Action |
|---------|--------|
| `p40` `i0` `d80` | Set Kp / Ki / Kd |
| `s50` / `m100` | Set base / max speed (0–255) |
| `g` / `x` | Go / stop |
| `t` | Toggle telemetry (sensors, flame, error, motor outputs) |
| `l` / `r` | Spin left / right motor for 1 s (wiring check) |
| `w` | Run the pump for 1 s |
| `?` | Print current settings |

Tuned values: Kp = 40, Ki = 0, Kd = 80, base speed 50, max speed 100, inner wheel down to −80.

## References

1. T. Anuradha, M. F. Ahmed, F. U. Khan, "Arduino controlled fire detection robot," *TTACA*, 2(2), pp. 1–5, 2023.
2. E. Edozie, T. Dickens, O. O. Wisdom, V. H. U. Eze, "Design and validation of advancing autonomous firefighting robot," *KJSET*, 3(1), pp. 56–62, 2024. doi:10.59568/KJSET-2024-3-1-06
3. M. A. Shehu et al., "Design and construction of a low-cost autonomous firefighting robot," *GJRECS*, 4(2), pp. 35–42, 2024. doi:10.5281/zenodo.10845943
4. U. B. Turai et al., "Design and construction of a low-cost autonomous firefighting robot using Bluetooth module and Arduino," *GJRECS*, 5(1), pp. 16–21, 2025. doi:10.5281/zenodo.14729667
5. J. Bintoro, B. Tamam, P. Yuliatmojo, "Rancang bangun robot line follower pemadam api memanfaatkan flame sensor dan Bluetooth berbasis Arduino," *JVoTE*, Universitas Negeri Jakarta.
6. A. Tonmoy, "Line follower emergency rescue robot," AUST.
7. A. Pandey et al., "Design and analysis of all-terrain differential-driven caterpillar-wheeled based unmanned fire extinguisher robot," *J. Applied Research and Technology*, 20(5), pp. 529–535, 2022.
8. M. P. Sivaram Kumar, S. Rajasekaran, "Line based geometrical path planning algorithm for extinguishing forest fires," *IJCA*, 52(8), pp. 22–26, 2012.
