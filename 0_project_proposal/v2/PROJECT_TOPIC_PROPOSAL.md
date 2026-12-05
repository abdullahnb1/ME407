# ME 407 Mechanical Engineering Design — 2026–2027 Fall
## Project Topic Proposal

---

### Design of a Modular Omniwheel Autonomous Mobile Robot for Domestic Assistance and Indoor Transport
**(Sponsored by METU ROMER & BEKO)**

---

### Definition of the Problem:
In recent years, robotics has steadily transitioned from structured industrial floors into unstructured residential living spaces to assist with household chores, elderly care, and domestic logistics. However, existing service platforms present key limitations:
1. **Kinematic Restrictions in Constrained Spaces:** Conventional differential drive and Ackermann steering robots require non-zero turning radii, hindering navigation through narrow domestic doors (700 mm), cluttered corridors, and tight furniture arrangements.
2. **Monolithic, Single-Purpose Architectures:** Commercial consumer robots are typically single-function units (e.g., dedicated vacuum cleaners) with closed architectures that cannot carry custom top payloads or adapt to varying household tasks.
3. **Acoustic Noise & Harsh Industrial Styling:** Many research platforms feature loud gearboxes and sheet-metal industrial aesthetics that are unsuitable and intimidating in quiet domestic environments.

To address these challenges, this project aims to design, build, and validate a **compact, whisper-quiet Modular Omniwheel Autonomous Mobile Robot** tailored for indoor domestic assistance. The platform features an omnidirectional drivetrain (omniwheels / mecanum configuration) enabling full 3-DOF holonomic planar motion (lateral strafing, diagonal translation, and zero-radius in-place rotation). 

A core feature is a **universal quick-release modular payload deck** equipped with regulated power rails and digital communication. The robot can be rapidly reconfigured to serve as:
- A domestic indoor courier ("Getir-Götür") carrying meals, medication, or laundry.
- An assistive platform supporting a lightweight multi-DOF robotic manipulator arm.
- An autonomous indoor SLAM and home-monitoring unit.

![AI-generated conceptual rendering designed according to the project requirements](3-Images/project_proposal_concept.jpg)
*Figure 19.1 — AI-generated conceptual rendering designed according to the project requirements, illustrating the modular domestic omniwheel autonomous vehicle operating in a home environment with a low-profile base, quick-release deck, and swappable assistive payload.*

---

### Commercial Products and Example Systems:
- [**TurtleBot 4 Standard / Lite (Clearpath Robotics)**](https://clearpathrobotics.com/turtlebot-4/): Widely used ROS2 differential-drive mobile base; lacks holonomic lateral translation and integrated swappable payload bus.
- [**AgileX Robotics LIMO**](https://global.agilex.ai/products/limo-corot): Multi-modal steering mobile robot capable of omnidirectional drive, but built as a small desktop educational unit with limited domestic payload capacity.
- [**Temi Personal Robot**](https://www.robotemi.com/): Commercial domestic assistant; restricted to differential drive with a fixed non-modular display column.
- [**Labrador Systems Retriever**](https://labradorsystems.com/): Dedicated assistive indoor delivery platform for eldercare; relies on a proprietary non-modular lifting system with high commercial cost.

---

### Project Requirements:
- The drivetrain must achieve full **3-DOF planar holonomic locomotion** ($v_x, v_y, \omega_z$) with zero-radius turning to negotiate tight residential spaces.
- The vehicle chassis must support a minimum payload capacity of **3.0 kg** mounted on the top deck while preserving structural rigidity.
- The chassis must traverse interior floor transitions and door thresholds up to **8 mm** in height without bottoming out or wheel slip.
- The system must be powered by an internal rechargeable battery pack providing at least **60 minutes** of active operational runtime under nominal payload.
- An integrated **Power Distribution Board (PDB)** must supply regulated **5V @ 3A**, **12V @ 5A**, and unregulated **24V battery bus** with serial/USB communications to top payloads.
- Low-level microcontroller firmware must implement closed-loop PID velocity control and forward/inverse kinematics.
- Autonomous controller (onboard SBC running ROS2/micro-ROS) must interface with depth sensors for mapping, localization, and collision avoidance.
- The vehicle must maintain a whisper-quiet acoustic signature (**$< 48\text{ dBA}$**, tentative) and include soft perimeter bumpers for domestic safety.
- Motion planning must enforce acceleration limits for smooth, spill-resistant transport of liquids and beverages.
- An easily accessible physical Emergency Stop (E-Stop) button must be integrated.
- **Automatic Docking & Charging:** Self-docking charging station capability when the battery drops below 20%. *(BONUS)*
- **Voice / Gesture Command Interface:** Integration of basic acoustic or gesture commands for domestic "fetch" and "go-home" tasks. *(BONUS)*

---

### Design Specifications:
- **Outer Dimensions:** Maximum outer diameter $\le 420\text{ mm}$, base chassis height $\le 200\text{ mm}$.
- **Payload Capacity:** Minimum 3.0~kg top-deck payload capacity.
- **Kinematics & Motion:** 3-DOF planar holonomic motion with zero turning radius.
- **Drive Architecture:** 3-wheel (120°) or 4-wheel omnidirectional drive with rigid brackets.
- **Operating Velocity:** 0.4~m/s nominal cruising speed, up to 0.8~m/s maximum.
- **Obstacle Clearance:** Traverses up to 8~mm door thresholds and floor transitions.
- **Operational Runtime:** $\ge 60\text{ minutes}$ continuous operation per charge.
- **Acoustic Noise:** $< 48\text{ dBA}$ measured at 1.0~m (tentative).
- **Auxiliary Power Output:** Regulated 5V (3A), 12V (5A), and 24V raw battery rail.
- **System Type:** Autonomous electromechanical mobile platform.

---

### Design Criteria (Tentative):
- Holonomic 3-DOF Kinematics & Motion Control (30%)
- Deck Interface (20%)
- Autonomous Navigation, SLAM & Collision Avoidance (10%)
- Domestic Acoustics & Ergonomic Safety (5%)
- Electrical Architecture, PDB & Battery Management (15%)
- Structural Rigidity, Baseplate Integrity & FEA Verification (10%)
- Compactness & Design for Manufacturing/Assembly (DFMA) (10%)

---

### Extent of Support & Sponsorship:

#### Main Project Sponsor — METU ROMER (Center for Robotics and Artificial Intelligence)
- **Primary Sponsorship:** METU ROMER is the **main sponsor** of the project.
- **Manufacturing & Machining Support:** ROMER will provide all mechanical manufacturing support (CNC milling, lathe turning, laser cutting, 3D printing), all component procurement (geared motors, encoders, motor drivers, depth cameras, onboard computers, battery packs), and access to indoor robotics testing facilities and technical advising.

#### Industry Partner — BEKO
- **Engineering Advising:** BEKO will provide **engineering advising** on domestic service robotics, household appliance integration, ergonomic safety constraints, and consumer reliability standards. *(Note: BEKO provides engineering advisory support; all fabrication and component purchases are covered by ROMER.)*

#### Points of Contact:
- **Ahmet Deniz Eröz** — Mechanical Engineer & Robotics M.Sc. Student at METU (ROMER – BEKO)  
  📞 Tel: **0 553 414 35 48**
- **Abdul Rehman Mustafa** — Mechanical Engineer & Robotics M.Sc. Student at METU (BEKO)  
  📞 Tel: **0 552 844 84 29**
