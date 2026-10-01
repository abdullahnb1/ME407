# ME 407 Mechanical Engineering Design — 2026–2027 Fall
## Project Proposal: Design of a Modular Omniwheel Autonomous Mobile Robot for Domestic Assistance and Indoor Transport

**Course:** ME 407 Mechanical Engineering Design  
**Academic Term:** Fall 2026–2027  
**Project Group:** Group Proposal (8 Members)  
**Project Sponsor:** METU ROMER (Center for Robotics and Artificial Intelligence)  

---

### Definition of the Problem

In recent years, robotics has steadily transitioned from structured industrial environments into unstructured human living spaces. In domestic environments, robotic systems are increasingly deployed to alleviate daily household chores, provide excess free time for families, and offer critical assistive care for the elderly and individuals with reduced mobility. Current literature and commercial markets feature various robotic arms, automated floor vacuum cleaners, and service platforms. 

However, existing domestic and service robotics solutions suffer from significant shortcomings:
1. **Prohibitively Expensive or Excessively Industrial:** Most capable mobile bases available for development (such as industrial AGVs or research platforms like Clearpath or TurtleBot 4) cost thousands of dollars, feature harsh, industrial sheet-metal styling, and are acoustically disruptive.
2. **Intrusive Aesthetics and Acoustic Noise:** Home occupants are reluctant to integrate intimidating, utilitarian machinery into living rooms or bedrooms. Domestic robots must operate with whisper-quiet acoustics and integrate harmoniously into warm home interiors without appearing menacing.
3. **Monolithic, Closed Architectures:** Existing consumer robots are single-purpose (e.g., a robotic vacuum cannot carry items or hold an arm). If a family needs an assistive manipulator, an indoor courier, or a mobile mapping sensor, they are forced to purchase multiple costly, disparate devices. Furthermore, when an updated manipulator or sensor is introduced, the entire robot must be replaced because the chassis and payload cannot be decoupled.
4. **Kinematic Maneuverability Limits in Tight Spaces:** Conventional two-wheel differential drive or Ackermann steering robots require substantial clearance and non-zero turning radii to navigate around furniture, chairs, tight corridor corners, and narrow domestic doorways.

To address these challenges, our team proposes the design, fabrication, and validation of a **Modular Omniwheel Autonomous Mobile Vehicle** tailored specifically for home environments. The robot utilizes an omnidirectional chassis (employing a 3-wheel or 4-wheel omni/mecanum drive configuration) to achieve full 3-DOF holonomic planar motion—translating laterally, diagonally, and rotating simultaneously with zero turning radius. 

Central to the design is a **universal, quick-release modular payload platform**. The top deck features standardized mechanical mounting points, a regulated multi-voltage power bus, and a high-speed communication interface. Depending on user needs, the vehicle can be rapidly reconfigured to support:
- **A "Getir-Götür" (Fetch & Carry) Domestic Courier:** Equipped with an anti-slip serving tray or carrier bin to silently transport meals, beverages, medication, laundry, or groceries between rooms.
- **An Assistive Robotic Manipulator:** Mounting a lightweight multi-DOF robotic arm to assist with household tidying, opening low cabinets, or retrieving fallen objects for elderly users.
- **An Autonomous Mapping & SLAM Unit:** Integrating 2D/3D LiDAR and depth cameras to generate high-resolution floor plans, inspect home safety, and navigate obstacles autonomously.
- **A Low-Profile Standby Base:** Removing tall payloads enables the compact robot to automatically dock and recharge underneath low-clearance tables, sofas, or beds when idle.

---

### Conceptual Design Visualization

![Conceptual Rendering of the Modular Domestic Omniwheel Robot](3-Images/project_proposal_concept.jpg)
*Figure 19.1 — Conceptual rendering of the modular domestic omniwheel autonomous vehicle operating in a living room, highlighting the low-profile omnidirectional base, domestic aesthetic trim, quick-release modular deck, detachable beverage tray, and compact robotic manipulator.*

---

### Video Links and Example Projects

- **TurtleBot 4 / iRobot Create 3 Platform (Benchmark Academic Service Base):**  
  https://www.youtube.com/watch?v=0kF6x4Bv71c
- **AgileX LIMO / Scout Omni-directional Research Platform:**  
  https://www.youtube.com/watch?v=b4O6N8mI3q8
- **Hello Robot Stretch — Lightweight Home Mobile Manipulator:**  
  https://www.youtube.com/watch?v=oEeV8Ckgv2w
- **Omniwheel / Mecanum Kinematics and Domestic Agility Demonstrations:**  
  https://www.youtube.com/watch?v=u-XabXlK_pA
- **KUKA youBot — Modular Omnidirectional Mobile Manipulator Concept:**  
  https://www.youtube.com/watch?v=tTfqhRz1hR8

---

### Commercial Products and State-of-the-Art

- **TurtleBot 4 Standard / Lite (Clearpath Robotics):** Standard mobile robotics research platform based on iRobot Create 3; however, it lacks holonomic omnidirectional movement and has limited payload modularity for home tasks.
- **AgileX Robotics LIMO:** Multi-modal steering mobile robot, capable of omniwheel operation, but expensive and designed strictly as a small desktop lab unit rather than a functional domestic carrier.
- **Temi Personal Robot:** Commercial autonomous domestic assistant, but features a fixed, non-modular screen and differential wheels that cannot carry arbitrary top payloads or perform lateral strafing.
- **Labrador Systems Retriever:** Assistive indoor delivery robot for elderly care; effective but relies on a proprietary, non-modular lift mechanism with high commercial cost.

---

### Intended Users, Applications & Project Sponsor

- **Project Sponsor — METU ROMER (Center for Robotics and Artificial Intelligence):**  
  The project is officially sponsored by **METU ROMER**. ROMER will provide all mechanical manufacturing support (CNC milling, laser cutting, turning, 3D printing), electronic drive components, motors, encoders, rechargeable battery packs, sensors (LiDAR, depth camera), onboard compute modules, and access to indoor robotics testing facilities.
- **Intended Users and Applications:**
  1. **Elderly Individuals and People with Reduced Mobility:** Autonomous transport of daily medication, glasses, water, and lightweight items directly to armchairs or bedsides without requiring repeated standing.
2. **Smart Home Households:** Everyday chore offloading—acting as a silent indoor courier ("getir-götür") carrying laundry baskets, snacks, or groceries from the entrance to the kitchen.
3. **Robotics Researchers & Makers:** A reliable, low-cost, open-interface holonomic base that accepts customized manipulator arms, sensor arrays, or specialized tooling without redesigning the drivetrain.

---

### Main Functions the Product Must Perform

1. **Holonomic 3-DOF Locomotion:** Translate in any planar direction ($x, y$) and rotate ($\theta$) independently and concurrently with smooth velocity transitions.
2. **Zero-Radius Turning in Constrained Spaces:** Navigate through tight 700 mm interior doorways and negotiate narrow gaps between furniture without repositioning maneuvers.
3. **Standardized Quick-Release Payload Interface:** Allow an operator to manually mount or swap top payloads (tray, arm, sensor pod) in less than 60 seconds without complex hand tools.
4. **Autonomous Navigation and Obstacle Avoidance:** Sense dynamic obstacles (pets, human feet, toys) and adjust trajectory safely in real-time.
5. **Regulated Auxiliary Power & Data Delivery:** Provide protected 5V, 12V, and 24V DC power rails and serial/USB communication to energized payloads directly through the top plate.
6. **Smooth, Spill-Resistant Motion Control:** Implement acceleration-limited motion profiles to prevent liquid spills when carrying beverages.
7. **Whisper-Quiet Domestic Operation:** Maintain motor and drivetrain noise below standard ambient conversation levels to ensure unobtrusive integration into the living space.

---

### Project Requirements

#### Mechanical & Structural Requirements
- The vehicle chassis must support a minimum payload capacity of **3.0 kg** mounted on the top plate while preserving structural rigidity.
- The drivetrain must utilize omnidirectional wheels (omniwheels or mecanum wheels) arranged in a balanced configuration (3-wheel 120° or 4-wheel orthogonal/mecanum) with independent suspension or compliant mounting to ensure continuous all-wheel ground contact over uneven floor tiles.
- The overall footprint must be compact (maximum outer diameter $\le 420\text{ mm}$, base height $\le 140\text{ mm}$) to easily clear domestic furniture and standard door thresholds.
- The chassis must be capable of traversing interior floor transitions and door thresholds up to **8 mm** in height (carpets, door sills) without bottoming out or jamming.
- The top deck must incorporate a mechanical latching mechanism with kinematic locating pins for repeatable, vibration-free payload retention.

#### Electrical & Actuation Requirements
- Each omniwheel must be independently driven by a high-torque, low-noise DC geared motor equipped with quadrature optical or magnetic encoders.
- The system must be powered by an internal rechargeable battery pack (e.g., 24V Li-ion or LiFePO4) providing at least **90 minutes** of active operational runtime under a nominal 2 kg payload.
- An integrated Power Distribution Board (PDB) must supply regulated power rails (**5V @ 3A**, **12V @ 5A**, and unregulated **24V battery bus**) through a standardized top-deck connector for active payloads.
- Battery management with low-voltage cutoff, overcurrent protection, and an external charging port must be integrated.

#### Software & Control Requirements
- Low-level microcontroller firmware (e.g., STM32 / ESP32) executing closed-loop PID velocity control for motors.
- Implementation of forward and inverse kinematics for holonomic omniwheel motion, converting desired velocity commands $(v_x, v_y, \omega_z)$ to individual wheel speeds.
- High-level autonomous controller (onboard Single Board Computer such as Raspberry Pi / Jetson running ROS2 or micro-ROS) interfacing with obstacle sensors (2D LiDAR / ToF / Ultrasonic) for mapping, path planning, and collision avoidance.
- Smartphone / Web-based graphical interface for direct teleoperation and waypoint dispatch (e.g., "Go to Kitchen", "Deliver to Living Room").

#### Safety & Ergonomic Requirements
- **Whisper-Quiet Operation:** Acoustic noise level must not exceed **xx dBA** measured at a 1.0-meter distance during normal cruising. (To be decided)
- **Physical Safety:** Soft-edged perimeter bumper or rubberized edging to protect home furniture and baseboards from scuffs or impact damage.
- Easily accessible hardware Emergency Stop (E-Stop) button.
- Software-enforced speed and acceleration limits to eliminate tipping hazards and prevent beverage spillage during transit.

#### Bonus Features
- **Automatic Inductive or Contact Docking:** Self-docking charging station capability when the battery falls below 20%.
- **Voice or Gesture Command Integration:** Simple speech command triggering for basic "come here" or "go home" domestic tasks.

---

### Initial Design Specifications

| Parameter | Target Specification | Verification / Justification |
|:---|:---:|:---|
| **Base Outer Diameter** | $\le 400\text{ mm}$ | Fits comfortably between chair legs and through 700 mm domestic doors |
| **Chassis Height (without payload)** | $\le 140\text{ mm}$ | Permits low-profile docking under sofas and tables |
| **Base Curb Weight** | $6.0 - 8.5\text{ kg}$ | Portable by one person, sufficient mass for floor traction |
| **Rated Payload Capacity** | $\ge 3.0\text{ kg}$ | Accommodates multi-DOF manipulator arm (1–2 kg) or couple of beverages|
| **Max Linear Velocity ($v_{xy}$)** | $0.5 - 0.8\text{ m/s}$ | Safe domestic walking speed, fast enough for practical transport |
| **Max Rotational Velocity ($\omega_z$)** | $\ge 1.5\text{ rad/s}$ ($~85^\circ/\text{s}$) | Fast reorientation in tight corners |
| **Turning Radius** | $0.0\text{ mm}$ (True Holonomic) | Pure lateral translation without turning body |
| **Acoustic Noise Level** | $\le xx\text{ dBA}$ @ $1.0\text{ m}$ | Whisper-quiet for living rooms, libraries, and bedrooms |
| **Continuous Battery Runtime** | $\ge 60\text{ minutes}$ | Tested under continuous motion with 2 kg payload |
| **Obstacle / Threshold Clearance** | $\ge 8\text{ mm}$ | Crosses standard carpet edges and room transition thresholds |
| **Auxiliary Power Outputs** | 5V (3A), 12V (5A), 24V unregulated | Standard power for cameras, microcontrollers, and arm servos |

---

### Design Criteria

1. **Holonomic Maneuverability & Kinematic Agility:** Capability to translate simultaneously along any planar vector and rotate with high positional accuracy.
2. **Modularity & Reconfigurability:** Mechanical, electrical, and data interface simplicity, allowing non-expert users to swap payloads cleanly.
3. **Domestic Friendliness & Acoustic Discretion:** Sleek consumer aesthetics (matte finishes, organic contours) combined with whisper-quiet gearboxes to prevent domestic annoyance.
4. **Structural Rigidity & Payload Stability:** Low center of mass, deflection-free chassis plates under dynamic loading, and acceleration smoothing to prevent cargo tipping.
5. **Human & Furniture Safety:** Compliant perimeter bumper, fail-safe electronic brakes, obstacle stopping distance $< 150\text{ mm}$.
6. **Feasibility & Full Sponsor Support:** Full backing by **METU ROMER** for all components, sensors, actuators, and manufacturing processes (laser cutting, CNC milling, turning, 3D printing), ensuring complete technical and budget feasibility within the semester.

---

### Extent of Support & Sponsorship (METU ROMER)

- **Industrial & Research Sponsor — METU ROMER:**
  - **Component & Hardware Provision:** ROMER will provide all active and passive components—including geared DC motors with encoders, motor driver modules, rechargeable battery packs with BMS, onboard computer (ROS2 SBC), microcontrollers (STM32/ESP32), 2D LiDAR, and depth sensors.
  - **Manufacturing Facilities:** Full access to ROMER prototyping laboratories and equipment (precision CNC milling, laser cutting, lathe turning, industrial 3D printing).
  - **Testing & Indoor Arena:** Access to ROMER indoor robotics test environments and motion tracking facilities for validating odometry, obstacle avoidance, and holonomic kinematics.
  - **Technical Mentorship:** Guidance and technical alignment from ROMER research engineers.

