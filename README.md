<div align="center">

<img src="assets/banner.svg" width="100%" alt="University of Bristol: Bio-Inspired Artificial Intelligence, Krabby pipeline robot, 2023-2024"/>

# Bio-Inspired Artificial Intelligence: Krabby, a crab-inspired subsea pipeline robot

![MSc Robotics](https://img.shields.io/badge/MSc_Robotics-2023--2024-0A0A0A?style=for-the-badge)
![Bio-Inspired Robotics](https://img.shields.io/badge/Bio--Inspired_Robotics-B01C2E?style=for-the-badge)
![MuJoCo](https://img.shields.io/badge/MuJoCo-Simulation-0072F5?style=for-the-badge)
![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Subsea Inspection](https://img.shields.io/badge/Subsea_Inspection-0F766E?style=for-the-badge)

**A six-legged robot that walks subsea pipelines, looking for damage before it becomes a leak.**

<img src="media/krabby.gif" width="100%" alt="Simulated six-legged crab robot walking along a subsea pipeline"/>

[Why it matters](#why-it-matters) · [The design](#the-design) · [Nord Stream](#nord-stream) · [Europe 2030](#europe-2030) · [Simulation](#simulation) · [Swarm](#future-scope-a-krabby-swarm)

[Pitch deck](Investor%20Pitch%20Deck/Brac-%20pitch.pdf) · [Video](https://youtu.be/HNwetTt7qYg) · [Mechanical design](docs/DESIGN.md) · [CAD](cad/step/) · [Code](sim/krabby.py)

</div>

> A student concept from BRAC (Biomimetic Remote Aquatic Company) Robotics, developed further in simulation. Not yet built or sea-trialled.

## Why it matters

Europe's gas pipelines cross busy, rough seas. Much of the damage that threatens them, such as corrosion, lost coating, seabed scour and anchor strikes, starts small. It is found by looking closely and often, which usually means a ship and a remotely operated vehicle. Krabby's idea is a small robot that stays on the pipe and does that looking.

## The design

![Krabby, studio render](media/krabby_studio.png)

A crab is low, wide and hard to knock over. Krabby borrows that shape to hold on to a curved pipe in a current.

| From the crab | On Krabby | What it does |
| --- | --- | --- |
| Carapace | Free-flooding shell over buoyancy foam | Protects the body and keeps the robot upright in water |
| Walking legs | Six legs, three joints each | Straddle the pipe and walk in an alternating tripod gait |
| Claws | Two ridged pincers | Gripping and handling |
| Eye stalks | Two cameras | See ahead |
| Swimming legs | Two pan-tilt thrusters | Hold position and help it back onto the pipe |
| Belly | Ultrasonic array, corrosion protection probe, camera and lights | Check wall thickness, protection and surface condition |

Inside are two pressure cylinders, one for the battery and one for the computer. An acoustic modem handles communication, since radio barely travels through seawater.

![Exploded view](media/exploded.png)

More on buoyancy, sealing, materials and loads: [mechanical design](docs/DESIGN.md).

## Nord Stream

On 26 September 2022, explosions ruptured three of the four Nord Stream pipeline strings in the Baltic Sea. Denmark [concluded it was deliberate sabotage](https://www.rte.ie/news/europe/2024/0226/1434437-nord-stream-probe); Sweden [closed its case](https://sakerhetspolisen.se/ovriga-sidor/other-languages/english-engelska/press-room/news/news/2024-02-07-investigation-into-gross-sabotage-has-been-closed.html) for lack of jurisdiction. A [trial of a Ukrainian suspect](https://www.courthousenews.com/nord-stream-sabotage-trial-opens-against-ex-ukrainian-officer) opened in Germany in October 2026. The defendant denies the charges and there is no verdict yet.

It showed how exposed seabed infrastructure is, and how hard it is to watch. A crawler would not stop an explosion, but a fleet that inspects often could help with:

| Before | After |
| --- | --- |
| Keeping a recent picture of the pipe | Comparing damage against that picture |
| Spotting new objects or disturbed seabed | Surveying nearby lines quickly |
| Catching corrosion and leaks early | Checking repairs over time |

Protection against attack also needs vessel surveillance, restricted zones, cooperation between states and repair capacity.

## Europe 2030

Krabby's part is indirect: it is an inspection tool that could support these goals.

| Goal for 2030 | Where pipeline inspection fits |
| --- | --- |
| Cut EU net greenhouse gas emissions by [at least 55%](https://eur-lex.europa.eu/eli/reg/2021/1119/oj) from 1990 levels | Finding leaks early reduces lost gas |
| Cut global methane emissions 30% from 2020 levels ([Global Methane Pledge](https://www.globalmethanepledge.org/)) | Subsea leak detection and repair |
| Protect [at least 30% of EU seas](https://environment.ec.europa.eu/strategy/biodiversity-strategy-2030_en) | Fewer spills and less disturbance from support ships |
| 50 million tonnes a year of CO₂ injection capacity ([Net-Zero Industry Act](https://eur-lex.europa.eu/eli/reg/2024/1735/oj)) | Offshore CO₂ pipelines will need integrity checks |
| Scale up renewable hydrogen ([REPowerEU](https://energy.ec.europa.eu/topics/eus-energy-system/hydrogen_en)) | New or converted subsea hydrogen lines would need inspection, with sensors qualified for hydrogen service |

<details>
<summary><b>European rules and standards in detail</b></summary>
<br/>

**Security and resilience (EU law)**

| Instrument | Relevance to pipelines |
| --- | --- |
| [CER Directive (EU) 2022/2557](https://eur-lex.europa.eu/eli/dir/2022/2557/oj) | Member states identify critical entities, including in gas and oil transmission; those entities assess risks, take resilience measures and report incidents |
| [NIS2 Directive (EU) 2022/2555](https://eur-lex.europa.eu/eli/dir/2022/2555/oj) | Cybersecurity duties for operators, including the control and monitoring systems around pipelines |
| [Offshore Safety Directive 2013/30/EU](https://eur-lex.europa.eu/eli/dir/2013/30/oj) | Major-accident prevention for offshore oil and gas operations |

Directives take effect through each member state's own law. The EU's 2025 [Cable Security Action Plan](https://digital-strategy.ec.europa.eu/en/factpages/eu-cable-security-action-plan) covers subsea cables, not pipelines, but uses the same cycle of prevent, detect, respond, repair and deter.

**Emissions**

[Regulation (EU) 2024/1787](https://eur-lex.europa.eu/legal-content/EN/TXT/HTML/?uri=CELEX:32024R1787) on methane requires leak detection and repair programmes (due 5 May 2025 for existing sites), including for components below sea level. A repair is to be attempted within 5 days of detection and completed within 30, subject to the regulation's conditions.

**Great Britain**

The EU directives above are not UK law. The [Pipelines Safety Regulations 1996](https://www.legislation.gov.uk/uksi/1996/825/contents) cover offshore pipelines too, and [regulation 13](https://www.legislation.gov.uk/uksi/1996/825/regulation/13/made) requires the operator to keep a pipeline in an efficient state, working order and good repair. HSE guidance is in [L82](https://www.hse.gov.uk/pubns/books/l82.htm).

**Technical standards** (industry standards, not laws by themselves)

| Standard | Scope |
| --- | --- |
| DNV-ST-F101 | Design, construction and operation of submarine pipeline systems |
| [DNV-RP-F116](https://www.dnv.com/oilgas/download/dnv-rp-f116-integrity-management-of-submarine-pipeline-systems.html) | Integrity management through service life, including inspection planning |
| DNV-RP-F107 | Risk assessment of pipeline protection against external interference |
| ISO 13623 / EN 14161 | Pipeline transportation systems for petroleum and natural gas |

Check the current edition and national adoption before relying on any of these.

</details>

## Simulation

![Krabby on a subsea pipeline](media/krabby.png)

MuJoCo simulates gravity, buoyancy, approximate water drag, friction and a current across the pipe.

| Result | Value |
| --- | --- |
| Mass | 48.5 kg (the deck targeted 20-25 kg) |
| Weight in seawater | 70 N |
| Walking speed | about 0.11 m/s (the deck assumed 0.9 m/s) |
| Cross-current it holds with thrusters | 0.5 m/s; it comes off at 0.75 m/s |
| Without thrusters | holds only in still water |

```bash
pip install -r requirements.txt
python cad/krabby_cad.py   # STEP files
python sim/krabby.py       # simulation and renders
```

These are model results, not measurements. The design is not yet watertight or proven: see [known gaps](docs/DESIGN.md#would-it-survive-underwater).

## Future scope: a Krabby swarm

The deck proposes several units per pipeline. None of the following is implemented yet.

| Task | Candidate approach | Why it suits the sea |
| --- | --- | --- |
| Split the pipeline | 1D coverage control (Voronoi partitions) | Each robot only needs its neighbours' positions |
| Assign inspections | Market auctions or CBBA (consensus-based bundle algorithm) | Decentralised and tolerant of a changing team |
| Agree on state | Event-triggered consensus | Sends messages only when something changes |
| Move data ashore | Delay-tolerant relay: store, carry and forward | Acoustic links are slow, lossy and intermittent |
| Confirm a defect | A second robot re-inspects with another sensor | Cuts false alarms |
| Survive a failure | Neighbours re-partition after missed heartbeats | No single point of failure |

```mermaid
flowchart LR
    A[Partition pipeline] --> B[Inspect own segment]
    B --> C{Anomaly?}
    C -- yes --> D[Auction a second look]
    D --> E[Fuse both readings]
    C -- no --> F[Share progress when in range]
    E --> F
    F --> G{Robot missing?}
    G -- yes --> A
    G -- no --> B
```

Flocking rules such as Reynolds' boids are a poor fit here: the robots are spread along a line, far apart, and cannot exchange positions often.

A first milestone would be a 2D pipeline simulator comparing fixed segments with auction-based allocation, measuring coverage time, messages sent and recovery after a robot is lost.

Further reading: Cortés et al., *Coverage control for mobile sensing networks* (2004); Choi, Brunet and How, *Consensus-based decentralized auctions for robust task allocation* (2009); Olfati-Saber, Fax and Murray, *Consensus and cooperation in networked multi-agent systems* (2007).

<details>
<summary><b>Original presentation slides</b></summary>
<br/>

<img width="49%" alt="Screenshot 2024-06-25 at 7 33 44 PM" src="https://github.com/pgeedh/Bio_Insipired_Artificial-Intellegence/assets/78837732/4a92fcc9-e7e7-4e82-bd92-003bb38dc1d4">
<img width="49%" alt="Screenshot 2024-06-25 at 7 33 47 PM" src="https://github.com/pgeedh/Bio_Insipired_Artificial-Intellegence/assets/78837732/3c46a762-4879-47f2-bed3-3a9ed18350a3">
<img width="49%" alt="Screenshot 2024-06-25 at 7 33 49 PM" src="https://github.com/pgeedh/Bio_Insipired_Artificial-Intellegence/assets/78837732/6f20d7e3-826a-4671-a11c-ed6386cd2c11">
<img width="49%" alt="Screenshot 2024-06-25 at 7 34 01 PM" src="https://github.com/pgeedh/Bio_Insipired_Artificial-Intellegence/assets/78837732/40257a6a-fb72-4990-bbb6-a72b80be6406">

The deck's cost, energy, speed, weight and revenue figures are predictions.

</details>

## About me

I'm **Pruthvi Geedh**, a robotics and physical AI engineer in London. I studied MSc Robotics at the University of Bristol, lead solutions engineering at Neuracore and founded ARTHÉ, an open-source robotics community. I work on VLA models, world models, imitation learning, perception, SLAM and navigation.

[![Website](https://img.shields.io/badge/Website-0A0A0A?style=for-the-badge&logo=framer&logoColor=white)](https://pruthvigeedh.com)
[![LinkedIn](https://img.shields.io/badge/LinkedIn-0A0A0A?style=for-the-badge&logo=linkedin&logoColor=white)](https://linkedin.com/in/pruthvigeedh)
[![X](https://img.shields.io/badge/X-0A0A0A?style=for-the-badge&logo=x&logoColor=white)](https://x.com/pgeedh99)
[![Newsletter](https://img.shields.io/badge/Newsletter-0A0A0A?style=for-the-badge&logo=substack&logoColor=white)](https://pruthvigeedh.substack.com)

## Academic integrity

This repository is for learning and reference. Do not submit any of it as your own assessed work. Cite what you use and follow your university's rules on plagiarism, collusion and the use of AI tools. It is not official University of Bristol material, BRAC Robotics is a coursework concept, and nothing here is an offer of investment.

## Tags

`university-of-bristol` `bio-inspired-robotics` `biomimetics` `artificial-intelligence` `mujoco` `hexapod` `swarm-robotics` `legged-robots` `underwater-robotics` `pipeline-inspection` `nord-stream`

## Licence

[MIT](LICENSE) for the simulation code and renders. The pitch deck, its third-party images and the University of Bristol name and logo are not covered.
