<div align="center">

<img src="assets/banner.svg" width="100%" alt="University of Bristol: Bio-Inspired Artificial Intelligence, Krabby pipeline robot, 2023-2024"/>

# Bio-Inspired Artificial Intelligence: Krabby, a crab-inspired subsea pipeline robot

![MSc Robotics](https://img.shields.io/badge/MSc_Robotics-2023--2024-0A0A0A?style=for-the-badge)
![Bio-Inspired Robotics](https://img.shields.io/badge/Bio--Inspired_Robotics-B01C2E?style=for-the-badge)
![MuJoCo](https://img.shields.io/badge/MuJoCo-Simulation-0072F5?style=for-the-badge)
![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Subsea Inspection](https://img.shields.io/badge/Subsea_Inspection-0F766E?style=for-the-badge)

<img src="media/krabby.gif" width="100%" alt="Simulated six-legged crab robot walking along a subsea pipeline"/>

</div>

Krabby is a student concept for inspecting subsea pipelines, pitched as BRAC (Biomimetic Remote Aquatic Company) Robotics. It borrows the crab's low, wide stance to stay on a pipe in a current.

[Pitch deck](Investor%20Pitch%20Deck/Brac-%20pitch.pdf) · [Presentation video](https://youtu.be/HNwetTt7qYg) · [Mechanical design](docs/DESIGN.md) · [Simulation code](sim/krabby.py)

## Design

![Krabby, studio render](media/krabby_studio.png)

| Part | Design |
| --- | --- |
| Carapace | Free-flooding crab shell over syntactic buoyancy foam |
| Six legs | Three sealed, oil-compensated joints each |
| Pincers and eyes | Ridged claws and stereo cameras on stalks |
| Hulls | Two aluminium pressure cylinders with double O-ring end caps |
| Thrusters | Two pan-tilt units for station-keeping and recovery |
| Pipe sensors | Ultrasonic wall thickness, cathodic protection probe, camera and lights |

![Exploded view](media/exploded.png)

**[Read the mechanical design](docs/DESIGN.md):** sealing, buoyancy, mass budget, pressure hull checks and actuator sizing. CAD: [STEP files](cad/step/).

The deck's cost, energy, speed, weight and revenue figures are predictions for a concept. This design comes out at 48.5 kg against the deck's 20-25 kg. Nothing has been built or sea-trialled. **It would not survive underwater as modelled**; see the [known gaps](docs/DESIGN.md#would-it-survive-underwater).

## Simulation

![Krabby on a subsea pipeline](media/krabby.png)

Built in 2026 from the deck's concept; it is not the original CAD or coursework code. MuJoCo simulates gravity, buoyancy at each body's centre, approximate water drag, friction and a cross-current. With thrusters the robot holds a 0.5 m/s cross-current and comes off at 0.75 m/s; without them it holds only in still water. The drag model is not CFD, and the underwater look is added after rendering.

```bash
pip install -r requirements.txt
python cad/krabby_cad.py   # STEP files
python sim/krabby.py       # simulation and renders
```

## Nord Stream and the protection of subsea pipelines

*Status as of December 2026.*

### What happened

On 26 September 2022, explosions in the Baltic Sea ruptured three of the four Nord Stream pipeline strings, with leaks in the Danish and Swedish exclusive economic zones. Sweden [closed its investigation](https://sakerhetspolisen.se/ovriga-sidor/other-languages/english-engelska/press-room/news/news/2024-02-07-investigation-into-gross-sabotage-has-been-closed.html) in February 2024 for lack of jurisdiction. Denmark [concluded it was deliberate sabotage](https://www.rte.ie/news/europe/2024/0226/1434437-nord-stream-probe) but did not bring a case. In Germany, the [trial of a Ukrainian suspect](https://www.courthousenews.com/nord-stream-sabotage-trial-opens-against-ex-ukrainian-officer) opened in Hamburg in October 2026. The defendant denies the charges and there is no verdict yet.

### What it means for inspection

Nord Stream was an attack, not corrosion. An inspection crawler would not have stopped it. What frequent close-range inspection can contribute:

- a recent baseline, so that new objects, disturbance or damage stand out
- earlier discovery of corrosion, coating damage, free spans, anchor or trawl damage and leaks
- faster assessment after an incident

Protection against deliberate attack also needs surveillance of vessels and the seabed, restricted zones, coordination between states, spare parts and repair capacity.

### European rules and standards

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

### Where Krabby would have to prove itself

A robot like this would need evidence that its sensors meet the accuracy an operator's integrity plan requires, safe contact with coatings and anodes, navigation and communication without a tether, reliable recovery, and secure handling of its data.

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

## Original presentation slides

<img width="49%" alt="Screenshot 2024-06-25 at 7 33 44 PM" src="https://github.com/pgeedh/Bio_Insipired_Artificial-Intellegence/assets/78837732/4a92fcc9-e7e7-4e82-bd92-003bb38dc1d4">
<img width="49%" alt="Screenshot 2024-06-25 at 7 33 47 PM" src="https://github.com/pgeedh/Bio_Insipired_Artificial-Intellegence/assets/78837732/3c46a762-4879-47f2-bed3-3a9ed18350a3">
<img width="49%" alt="Screenshot 2024-06-25 at 7 33 49 PM" src="https://github.com/pgeedh/Bio_Insipired_Artificial-Intellegence/assets/78837732/6f20d7e3-826a-4671-a11c-ed6386cd2c11">
<img width="49%" alt="Screenshot 2024-06-25 at 7 34 01 PM" src="https://github.com/pgeedh/Bio_Insipired_Artificial-Intellegence/assets/78837732/40257a6a-fb72-4990-bbb6-a72b80be6406">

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
