# Krabby mechanical design

A concept design, worked through in 2026 from the pitch deck. Nothing has been built or tested. The numbers come from the CAD ([`cad/krabby_cad.py`](../cad/krabby_cad.py)), the simulation ([`sim/krabby.py`](../sim/krabby.py)) and first-pass hand calculations.

![Exploded view](../media/exploded.png)

## Would it survive underwater?

**Not as modelled.** It shows a layout, not a build-ready machine. The known gaps:

| Gap | What would happen |
| --- | --- |
| Joint actuators are solid envelopes: no motor, shaft, seal or oil volume is designed | No basis to say the joints stay dry |
| Cables reach only the yaw actuators; hip and knee wiring is missing | 12 of the 18 joints have no power or signal path |
| Penetrators are solid bosses with no bore, connector or seal | Likely leak point on every hull |
| O-ring grooves are not sized to a seal standard | Seals may extrude or fail to seat |
| Cameras, lamps and acoustic modem have no pressure window or rated housing | They would flood |
| Thruster motors, pan-tilt drives and claw drives are not designed | No working recovery or grip |
| Compensator, foam grade and fasteners are not specified for 200 m | Possible crushing, loss of buoyancy or corrosion |
| No leak sensors, pressure relief or emergency buoyancy release | A leak could go unnoticed and lose the robot |
| Loses the pipe at 0.75 m/s cross-current in simulation | Comes off in a strong current |

Only the hull tubes and end caps have first-pass strength checks, and those ignore the holes and grooves.

## Design choices driven by the water

| Problem | Choice |
| --- | --- |
| Pressure | Only two small cylinders are dry. Everything else is flooded, oil-filled or solid |
| Joint sealing | Oil-filled actuators on a spring-loaded compensator, a shaft seal and a rubber boot |
| Hull sealing | Spigot end caps, each with two radial O-ring grooves; cable penetrators through the caps |
| Buoyancy | Syntactic foam high in the carapace, leaving the robot slightly heavy so the feet grip |
| Stability | Heavy items low and foam high, so buoyancy rights the robot |
| Corrosion | HDPE and POM where possible, anodised aluminium, zinc sacrificial anodes. Stainless fasteners need insulating washers against aluminium |
| Communication | Acoustic modem, because radio and Wi-Fi barely travel in seawater |
| Recovery | Lifting eye; pan-tilt thrusters can point down to lift it back onto the pipe |

The **carapace is not sealed**. It is a fairing with drain and vent holes. A watertight crab-shaped shell would trap a large volume of air and need to resist full depth pressure.

## Anatomy

| Crab | Krabby |
| --- | --- |
| Carapace | Toothed, domed fairing over the foam |
| Eye stalks | Stereo cameras |
| Claws | Pincers with ridged gripping faces (posed, not yet actuated in the model) |
| Six walking legs shown in the deck | 3 joints each: yaw, hip, knee. Coxa 70 mm, femur 170 mm, tibia 300 mm |
| Swimming legs | Two thrusters |
| Belly | Ultrasonic thickness array, cathodic protection probe, camera and lights facing the pipe |

## Mass and displacement

| Group | Mass (kg) | Displaced (L) |
| --- | --- | --- |
| Joint actuators (18) | 7.6 | 3.1 |
| Battery and electronics | 6.8 | 0.0 |
| Pressure hulls and end caps | 7.2 | 8.4 |
| Buoyancy foam | 6.4 | 15.1 |
| Carapace, aprons, eyes | 2.4 | 2.1 |
| Frame plates and saddles | 3.0 | 2.9 |
| Leg structure (6) | 5.2 | 3.3 |
| Claws | 3.5 | 3.3 |
| Thrusters | 1.0 | 0.4 |
| Sensors and comms | 3.7 | 1.1 |
| Compensator, cables, anodes, eye bolt | 1.7 | 0.6 |
| **Total** | **48.5** | **40.3** |

- Weight in seawater: **70 N** (7.1 kg).
- Centre of buoyancy is **33 mm above** the centre of mass, and within 3 mm fore and aft.
- The deck targets 20-25 kg. This layout is about twice that, mostly actuators, the 1 kWh battery, hulls and the foam needed to float them.

Bought-in items (actuators, battery, electronics, sensors) use assumed masses. Cable, fastener and oil masses are only roughly covered.

## Pressure hulls

Design depth 200 m, about 2.0 MPa. Hulls: 6061-T6, 120 mm outside diameter, 5 mm wall, 300 mm long.

| Check | Estimate | Margin |
| --- | --- | --- |
| Tube buckling (long-cylinder formula) | 12.7 MPa collapse | about 6 |
| Hoop stress (thin wall) | 24 MPa against 276 MPa yield | about 11 |
| End cap, flat plate, 14 mm, simply supported | 39 MPa | about 7 |

The penetrator holes, O-ring grooves, welds and fatigue are not analysed. A real hull needs a proof test.

## Walking in a current

MuJoCo, with buoyancy, approximate drag, wet-rubber friction of 0.6, a 1.2 m coated pipe and thruster station-keeping limited to 80 N.

| Cross-current | With thrusters | Without thrusters |
| --- | --- | --- |
| 0.0 m/s | holds | holds |
| 0.25 m/s | holds | comes off |
| 0.5 m/s | holds | comes off |
| 0.75 m/s | comes off | comes off |
| 1.0 m/s | comes off | comes off |

- Walking speed in the simulation is about **0.11 m/s**. The deck assumes 2 mph (0.9 m/s), so long pipeline coverage would need swimming or a much faster gait.
- Without thrusters the robot needs a way to clamp to the pipe. Gripping feet or the claws are the next design step.
- The drag model treats each body as a simple box. It is not CFD, and these limits need tank testing.

## Actuator sizing

Peak simulated torque: yaw 5 Nm, hip 11 Nm, knee 11 Nm, including runs where the robot lost its footing. Allowing a factor of three for current, impacts and a gripping load, specify about **35 Nm** per joint.

## Open items

- Gripping feet or an actuated clamp, and compliant ankles for field joints and anodes
- Claw and pan-tilt actuation
- Energy budget: 1 kWh over 10 hours allows only 100 W on average
- Compensator volume, seal selection, penetrator and connector choice
- Navigation without GPS: inertial, Doppler velocity log and acoustic positioning
- Tank trials before any claim about field performance

## Files

| File | Contents |
| --- | --- |
| [`cad/step/krabby.step`](../cad/step/krabby.step) | Full assembly |
| [`cad/step/body.step`](../cad/step/body.step), [`leg.step`](../cad/step/leg.step) | Body and one leg |
| [`results.json`](results.json) | Simulation output |
