# ME 407 Mechanical Engineering Design — Fall 2026–2027
## Meeting Minutes — Week 03: Faculty Advisors Review, Literature Survey Presentation & Comprehensive Feedback on Requirements & Specifications

---

### 📅 Meeting Information
- **Course:** ME 407 Mechanical Engineering Design
- **Term:** Fall 2026–2027
- **Meeting Type:** Faculty Supervisory Progress Review & Deliverable Feedback Session
- **Date & Time:** Tuesday, October 13, 2026 | 14:00 (UTC+3)
- **Location:** Mechanical Engineering G Building, Classroom G102 (ME G-102)
- **Meeting Status:** Completed & Action Items Distributed

---

### 👥 Attendees & Attendance
All 8 team members, Academic Advisors, and the Course Teaching Assistant were present.

| # | Attendee | Role / Subsystem | Attendance |
|---|----------|------------------|:----------:|
| 1 | **Prof. Dr. İlhan Erhan Konukseven** | Academic Advisor (Dept. of Mechanical Engineering) | Present |
| 2 | **Assoc. Prof. Dr. Ahmet Buğra Koku** | Academic Advisor (Dept. of Mechanical Engineering & ROMER) | Present |
| 3 | **Elvin Hoca** | Course Teaching Assistant (TA) | Present |
| 4 | **Abdullah Naci Bodur** | Electronics, Power Distribution & Embedded Communications | Present |
| 5 | **Ali Firas Ali Al-Bdaer** | Control Algorithms & Vehicle Dynamic Simulation | Present |
| 6 | **Zeynep Naz Alper** | Mechanism Design & Omniwheel Inverse Kinematics | Present |
| 7 | **Onur Çelik** | Mechanical Design & Main Chassis Structure | Present |
| 8 | **Hana Soliman** | Mechanical Design & Static Structural FEA | Present |
| 9 | **İlay Arpacıoğlu** | Autonomous Navigation & High-Level Vehicle Control | Present |
| 10 | **Omar Atoui** | Thermal Management & Fluid Dynamics Analysis | Present |
| 11 | **İrfan Eren Kalaycı** | Mechanical Design, Wheel Mounts & Vibration Analysis | Present |

---

### 🎯 Meeting Objectives & Agenda
1. **Report 1 (Literature Survey) Progress Presentation:** Present state-of-the-art findings on omnidirectional mobility, holonomic drivetrains, autonomous indoor navigation, and competitive benchmarking.
2. **Report 2 (Requirements & Specifications) Draft Presentation:** Present project definition, customer requirements, Quality Function Deployment (QFD), engineering design criteria, and target technical specifications.
3. **Comprehensive Feedback Session with Faculty Advisors:** Receive critical feedback and engineering guidance from Prof. Dr. İlhan Erhan Konukseven and Assoc. Prof. Dr. Ahmet Buğra Koku on draft deliverables.
4. **Actionable Directive Synthesis:** Formulate an immediate revision plan addressing advisor directives, emphasizing rigorous quantification of design criteria, ROMER test loop benchmarks, dynamic traction, maintenance prioritization, and DFMA logs.
5. **Final Submission Roadmap:** Align on responsibilities and deadlines for finalizing Reports 1 and 2.

---

### 📝 Detailed Discussion & Minutes

#### 1. Literature Survey (Report 1) Presentation & Technical Feedback
The Report 1 presentation was delivered by **Ali Firas Ali Al-Bdaer, İrfan Eren Kalaycı, Omar Atoui, Hana Soliman, and Onur Çelik**. Ali and İrfan introduced the report layout, document architecture, and introductory framing. Omar, Hana, and Onur presented the technical literature survey, commercial product benchmarking matrices, and patent reviews synthesized from the research database:

##### Key Advisor Directives on Report 1:
- **Figure-8 Trajectory & Dynamic Wheel Traction Analysis:**
  - Prof. Dr. İlhan Erhan Konukseven emphasized that kinematic models alone are insufficient for omnidirectional platforms.
  - The literature survey must address **wheel traction conditions and slip behavior during dynamic maneuvering**, specifically referencing standard benchmark maneuvers such as the **Figure-8 path**. Roller contact friction, normal force shifts under lateral acceleration, and traction loss on smooth indoor floors must be thoroughly explored.
- **Competitor Benchmarking Matrix:**
  - Assoc. Prof. Dr. Ahmet Buğra Koku advised enhancing the competitive matrix with clear quantitative comparisons (payload capacity, turning agility, battery life, cost, and maintenance complexity).

---

#### 2. Requirements & Specifications (Report 2) In-Depth Feedback
The Report 2 presentation was delivered by **Zeynep Naz Alper, İlay Arpacıoğlu, and Abdullah Naci Bodur**. Zeynep and İlay presented the Introduction, Project Definition, and operational scenarios. Naci presented the customer requirements, House of Quality (QFD), measurable engineering design criteria, and preliminary specifications. Prof. Dr. İlhan Erhan Konukseven and Assoc. Prof. Dr. Ahmet Buğra Koku provided comprehensive, item-by-item feedback:

```
┌──────────────────────────────────────────────────────────────────────────────────────────────────┐
│                             SUMMARY OF FACULTY ADVISOR DIRECTIVES                                │
├───────────────────────────────┬──────────────────────────────────────────────────────────────────┤
│ Critical Requirement          │ Advisor Instruction & Actionable Guidance                        │
├───────────────────────────────┼──────────────────────────────────────────────────────────────────┤
│ 1. Numerical Quantification   │ "Design Criteria must contain measurable, numerical values."     │
│ 2. Payload Threshold          │ Minimum 20 kg payload capacity (strictly quantified).            │
│ 3. Battery & Endurance Loop   │ ROMER continuous test loop: 5 km / 10 laps with 20 kg load.      │
│ 4. Navigation & Tracking      │ Centerline deviation measurement in a cardboard test corridor.   │
│ 5. Kinematics & Turning Spec  │ Clarify turning radius (R=0 for omniwheel) & performance doc.   │
│ 6. Reprioritization           │ Elevate Ease of Maintenance; lower priority of Compactness.     │
│ 7. Maintenance Metrics        │ Quantify battery swap time & require tool-less accessibility.    │
│ 8. Real-World Environment     │ Design for ROMER realities (traversing cables/joints vs carpets).│
│ 9. Stability & Dynamics       │ Analyze tipping risk, CoG height, and acceleration limits.       │
│ 10. DFMA & Time Logs          │ Target ROMER fabrication / 24-48h turnaround; log build times.  │
│ 11. Electrical Architecture   │ Full schematic diagram: 24V/12V/5V rails, PDB, sensors, compute. │
│ 12. Feature Scoping           │ Explicitly decouple core specifications from bonus features.     │
└───────────────────────────────┴──────────────────────────────────────────────────────────────────┘
```

##### 2.1 Universal Mandate: Strict Quantification of All Design Criteria (Notes 1, 7, 14, 16, 17, 18)
- Prof. İlhan Hoca stated unequivocally: **"Numerical limits are requested in almost all Design Criteria! Criteria must be measurable and contain explicit numbers."** Qualitative terms like "lightweight", "easy to use", or "stable" must be replaced with strict engineering ranges, tolerances, and threshold values.
- **Design Criteria 4 (Environmental Thresholds):** Must define exact numerical values for surface discontinuities and obstacles (e.g., maximum obstacle/threshold crossing height $\ge 15\text{ mm}$, floor cable bundle diameter up to $12\text{ mm}$, maximum ramp slope $\ge 5^\circ$).
- **Design Criteria 6 (Structural / Operational Boundaries):** Must establish numerical limits for structural deflection under maximum static/dynamic load ($\le 1.5\text{ mm}$ at midpoint), minimum factor of safety ($FOS \ge 2.0$), and linear speed envelope ($0.2\text{ m/s} \le v \le 1.0\text{ m/s}$).
- **Design Criteria 7 (Decomposition & Numerical Definitions - Notes 3, 9, 16):**
  - The team was instructed to **split Design Criteria 7 into three separate, independent criteria**:
    1. **Motion Repeatability:** Numerical repeatability threshold under repetitive point-to-point motion (e.g., positioning repeatability within $\pm 10\text{ mm}$ and heading repeatability within $\pm 1.5^\circ$).
    2. **Obstacle Avoidance Performance:** Numerical response time and stopping/rerouting distance (e.g., static obstacle detection at $\ge 1.5\text{ m}$, emergency stop within $300\text{ mm}$ at $0.8\text{ m/s}$).
    3. **Path Execution Accuracy:** Tracking accuracy along planned trajectories (cross-track error tolerance).
- **Design Criteria 8 (Operational Reliability & Duty Cycle - Note 17):** Must state explicit numerical operating hours, Mean Time Between Failures (MTBF) target, and thermal equilibrium limits ($T_{max} \le 55^\circ\text{C}$ for electronics enclosure).
- **Design Criteria 10 (Standards & Compliance - Note 18):** Relevant international standards (e.g., ISO 3691-4 for AGVs/AMRs, ISO 12100, IEC 60204-1) should be reviewed and cited; however, advisors noted that formal laboratory certification is impractical in a university setting. Instead, the team must define realistic, internally testable lab verification procedures reflecting the intent of these standards.

##### 2.2 Technical Specifications & Kinematic Definitions (Notes 2, 4, 15)
- **Specification Item 1 (Turning Radius & Performance Documentation):**
  - Because an omnidirectional robot can rotate about its own geometric center ($R_{turn} = 0\text{ mm}$), the specification must clarify the distinction between **zero-radius in-place rotation** and **dynamic curved trajectory radius** under non-zero translational velocities.
  - Comprehensive robot performance documentation (maximum linear speed, maximum angular velocity, acceleration curves) must be formally added under Item 1.
- **Dynamic Controller Quality (Note 4):**
  - Advisors emphasized that a high-grade closed-loop controller is critical. Feedforward acceleration compensation and closed-loop motor encoder feedback are necessary to minimize wheel slip, compensate for omniwheel roller inertia, and eliminate trajectory overshoot.
- **Specification Item 10 (Clearance Definition - Note 15):**
  - Item 10 must specify **clearance** as the minimum spatial safety margin/gap maintained between the outermost perimeter of the robot (including payload) and surrounding walls, doorframes, or obstacles during navigation (e.g., dynamic passing clearance $\ge 100\text{ mm}$, static docking clearance $\ge 25\text{ mm}$).

##### 2.3 Payload Capacity, Center of Gravity (CoG) & Tipping Stability (Note 5)
- **Payload Capacity:** Formally established as **minimum $20\text{ kg}$** ($m_{payload} \ge 20\text{ kg}$). All chassis load paths, motor torque calculations, suspension sizing, and brake holding torque must be engineered for this minimum rating.
- **Center of Gravity & Dynamic Tipping Analysis:**
  - With a 20 kg payload placed on the modular upper deck, the combined vehicle Center of Gravity (CoG) will elevate significantly.
  - Advisors required analytical calculations demonstrating tipping resistance:
    $$\frac{a_{max}}{g} < \frac{w_{track}}{2 \cdot h_{CoG}}$$
  - The team must determine the maximum allowable linear acceleration/deceleration ($a_{max}$) and cornering acceleration to prevent wheel lift-off during emergency stopping.

##### 2.4 Battery Measurement & The ROMER Testing Loop (Note 6)
- **Standardized Endurance Test Benchmark:**
  - Instead of theoretical battery discharge formulas, advisors required a physical, repeatable testing benchmark at METU ROMER:
  - **Loop Benchmark:** The robot must complete **5 km or 10 continuous laps carrying the full 20 kg payload after a 1-hour charge** (or standard full charge cycle) within the ROMER indoor testing course.
  - This closed loop will simultaneously validate battery capacity, thermal rise across motor drivers, and continuous odometry/SLAM drift over extended travel.

##### 2.5 Autonomous Navigation, SLAM & Centerline Deviation (Note 8)
- **Corridor Deviation Tracking Setup:**
  - To rigorously evaluate autonomous SLAM and path tracking performance, advisors suggested constructing a physical test corridor (using cardboard, foam boards, or standard modular partitions) inside ROMER.
  - **Centerline Deviation Metric:** The robot must navigate the corridor while recording real-time cross-track deviation from the corridor centerline:
    $$e_{centerline}(t) = |y_{actual}(t) - y_{centerline}| \le \text{Threshold (e.g., } \pm 20\text{ mm)}$$
  - This setup provides a simple, repeatable, and highly visual metric for SLAM tuning.

##### 2.6 Operational Environment & Prioritizing Maintenance Over Compactness (Notes 9, 10, 11)
- **Reprioritization — Lower Compactness Priority:**
  - Prof. İlhan Hoca clarified that extreme compactness is not a critical hurdle: *"Compactness is not a problem... it is lower on the priority list."*
  - The dimensional criterion should simply be practical: the robot must comfortably pass through standard ROMER doorways ($\ge 800\text{ mm}$) and navigate between lab workbenches.
- **Real-World Flooring — Cables over Carpets:**
  - Rather than assuming pristine flat carpets, the design must reflect the actual environment of METU ROMER: concrete/epoxy lab floors crossed by **loose cables, power conduits, floor joints, and door thresholds**. Wheel diameter and ground clearance must be sized to traverse these without getting beached.
- **Separate Compactness from Ease of Maintenance (Notes 9, 11):**
  - Compactness and maintenance must be decoupled into two separate criteria.
- **Elevate Ease of Maintenance:**
  - Maintenance must be prioritized near the top of Design Criteria.
  - Explicit criteria: **Battery replacement duration** must be quantified (e.g., complete battery swap within $\le 60\text{ seconds}$), and battery replacement must be **tool-less** (utilizing quick-release latches or magnetic retention brackets rather than requiring screwdrivers or wrenches).

##### 2.7 Prototyping, DFMA & Manufacturing Time Logs (Notes 12, 13)
- **ROMER-Centric Manufacturing:**
  - All mechanical and structural designs must be tailored to the manufacturing capabilities of METU ROMER and the ME department machine shop, or must be procurable/producible within a **24–48 hour rapid turnaround window**.
- **Production Time Logs:**
  - As an explicit production criterion, the team must establish and maintain separate fabrication time logs recording manufacturing duration for each fabricated part (CAM preparation, CNC/machining time, 3D printing duration, post-processing, and manual assembly hours).

##### 2.8 Electrical Architecture & Acoustic Metrics
- **Electrical Architecture Documentation:**
  - Advisors requested a dedicated electrical architecture schematic depicting the power distribution board (PDB), isolated DC-DC conversion stages (**24V unregulated motor bus, 12V compute/sensor bus, 5V logic bus**), BMS safety disconnects, microcontroller/SBC communication buses (CAN bus, USB, UART, Ethernet), and hardware E-Stop routing.
- **Acoustic Noise Metric & Measurement Distance:**
  - Acoustic criteria must specify both the decibel limit and the physical measurement distance (e.g., sound pressure level $< 50\text{ dBA}$ measured at a distance of $1.0\text{ m}$ under full payload cruise).

##### 2.9 Feature Scoping: Core Specifications vs. Bonus Features
- In Report 2, the team must clearly distinguish core engineering requirements from secondary bonus features. For instance, voice command processing and gesture recognition should be classified as optional high-level software extensions rather than core vehicle operational requirements.

---

#### 3. Traceability Matrix of Advisor Directives to Revisions

| Note # | Specific Feedback / Observation | Subsystem Affected | Actionable Revision in Final Report | Responsible Member(s) |
|:------:|----------------------------------|:------------------:|-------------------------------------|:---------------------:|
| **1, 14** | Numerical criteria requested in almost all Design Criteria | Systems / All | Convert all qualitative statements in DC table into explicit numerical limits and tolerances | Abdullah Naci Bodur (Lead), Zeynep Naz Alper, İlay Arpacıoğlu |
| **2** | Add robot performance documentation to Spec Item 1 | Navigation & Controls | Document full velocity, acceleration, and holonomic rotation profiles under Spec 1 | Ali Firas Ali Al-Bdaer, İlay Arpacıoğlu |
| **3, 9, 16** | Split DC-7 into 3 separate items with numerical definitions | Controls / Navigation | Split DC-7 into: (1) Repeatability ($\pm 10\text{ mm}$), (2) Obstacle Avoidance ($< 300\text{ ms}$ response), (3) Path Tracking | Ali Firas Ali Al-Bdaer, İlay Arpacıoğlu |
| **4** | Dynamic controller must be robust and high quality | Controls / Kinematics | Specify closed-loop encoder PID controller with feedforward acceleration profile | Ali Firas Ali Al-Bdaer |
| **5** | Numerical value required for payload capacity | Mechanical & Dynamics | Establish minimum payload capacity as $\ge 20\text{ kg}$; recalculate motor torque and FEA | Hana Soliman, Onur Çelik, İrfan Eren Kalaycı |
| **6** | Battery loop test benchmark at ROMER | Electrical & Systems | Define endurance spec: 5 km / 10 laps with 20 kg payload on a single charge cycle at ROMER | Abdullah Naci Bodur, İlay Arpacıoğlu |
| **7** | Numerical criteria for Design Criteria 6 | Structural / FEA | Quantify maximum chassis deflection ($\le 1.5\text{ mm}$), minimum $FOS \ge 2.0$, and operating speed | Hana Soliman, Onur Çelik |
| **8** | Centerline deviation measurement in corridor | Autonomous Navigation | Define SLAM centerline deviation metric ($\le \pm 20\text{ mm}$) using cardboard test corridor at ROMER | İlay Arpacıoğlu |
| **10** | Compactness is lower priority; define by ROMER doors | Mechanical Packaging | Lower compactness weight in QFD; set dimensional threshold to pass standard 800 mm ROMER doors | Onur Çelik, Zeynep Naz Alper |
| **11** | Prioritize Ease of Maintenance; tool-less battery swap | Mechanism / Electrical | Decouple maintenance; mandate tool-less battery swap under 60 s; establish modular quick-release | Abdullah Naci Bodur, Zeynep Naz Alper, Onur Çelik |
| **12, 13** | Design for ROMER shop; keep fabrication time logs | DFMA / Manufacturing | Restrict part geometry to ROMER shop envelope / 24-48h turnaround; add part manufacturing log template | İrfan Eren Kalaycı, Onur Çelik, Hana Soliman |
| **15** | Clarify "Clearance" in Spec Item 10 | Navigation / Safety | Define clearance as dynamic passing margin ($\ge 100\text{ mm}$) and static docking gap ($\ge 25\text{ mm}$) | İlay Arpacıoğlu, Onur Çelik |
| **17** | Numerical definition for Design Criteria 8 | Reliability / Thermal | Specify MTBF target ($\ge 500\text{ hrs}$) and thermal steady-state limit ($T_{case} \le 55^\circ\text{C}$) | Omar Atoui |
| **18** | Research standards for DC-10 but create testable lab metrics | Systems / Compliance | Reference ISO 3691-4 and define internal lab verification test procedures | Abdullah Naci Bodur, Hana Soliman |
| **Docx** | Figure-8 trajectory and dynamic traction under slip in R1 | Drivetrain Kinematics | Add Figure-8 trajectory analysis and roller slip friction dynamics to Report 1 literature survey | Omar Atoui, Hana Soliman, Onur Çelik (with Ali & İrfan) |
| **Docx** | Electrical architecture block diagram | Electrical Architecture | Add comprehensive power bus schematic (24V/12V/5V rails, PDB, BMS, signal routing) | Abdullah Naci Bodur |
| **Docx** | Noise level measurement (dB level and distance) | Ergonomics / Acoustics | Set acoustic criterion: $< 50\text{ dBA}$ measured at a distance of $1.0\text{ m}$ | Abdullah Naci Bodur, Omar Atoui |
| **Docx** | Tipping, CoG position, and acceleration analysis | Dynamics / FEA | Calculate dynamic tipping threshold, CoG height ceiling with 20 kg load, and maximum braking deceleration | Hana Soliman, Ali Firas Ali Al-Bdaer, Onur Çelik |
| **Docx** | Differentiate bonus features (gesture/voice commands) | Software Architecture | Move gesture and voice control to "Bonus / Auxiliary Interfaces" section in Report 2 | İlay Arpacıoğlu, Zeynep Naz Alper |

---

### 📋 Action Items & Next Steps

| Task ID | Action Item Description | Responsible Member(s) | Target Deadline | Deliverable |
|:-------:|-------------------------|------------------------|:---------------:|-------------|
| **AI-3.1** | Revise Report 1 Literature Survey: Incorporate Figure-8 trajectory slip dynamics and omniwheel traction literature | Omar Atoui, Hana Soliman, Onur Çelik (with Ali & İrfan) | Oct 19, 2026 | Revised Section 2 of Report 1 |
| **AI-3.2** | Update Design Criteria table with rigorous numerical values, thresholds, and tolerances for all items (DC-4, DC-6, DC-8, DC-10) | Abdullah Naci Bodur (with Zeynep & İlay) | Oct 19, 2026 | Quantified Design Criteria Table |
| **AI-3.3** | Split DC-7 into 3 separate items (Repeatability, Obstacle Avoidance, Path Tracking) with explicit numerical tolerances | Ali Firas Ali Al-Bdaer, İlay Arpacıoğlu | Oct 19, 2026 | Decomposed DC-7 Criteria |
| **AI-3.4** | Formalize $20\text{ kg}$ payload rating across chassis FEA, dynamic tipping calculations, and motor torque models | Hana Soliman, Onur Çelik, Ali Firas Ali Al-Bdaer | Oct 20, 2026 | Structural & Stability Calculation Sheet |
| **AI-3.5** | Formulate ROMER testing protocols: 5 km/10-lap endurance loop benchmark and cardboard corridor centerline deviation test | İlay Arpacıoğlu, Abdullah Naci Bodur | Oct 20, 2026 | Test Protocol Appendix for Report 2 |
| **AI-3.6** | Redesign battery retention mechanism for tool-less quick swap under 60 seconds; elevate Ease of Maintenance in QFD | Zeynep Naz Alper, Onur Çelik, Abdullah Naci Bodur | Oct 20, 2026 | Battery Latch CAD & Updated QFD |
| **AI-3.7** | Create Electrical Architecture block diagram showing 24V/12V/5V rails, PDB, BMS, microcontrollers, and acoustic noise spec | Abdullah Naci Bodur | Oct 20, 2026 | Electrical Architecture Diagram |
| **AI-3.8** | Establish DFMA Fabrication Time Log template and verify ROMER 24–48h machining feasibility | İrfan Eren Kalaycı, Onur Çelik | Oct 21, 2026 | Manufacturing Log Template |
| **AI-3.9** | Final team assembly and cross-review of final Report 1 and Report 2 submissions | All Team Members | Oct 22, 2026 | Final Report 1 & Report 2 Documents |
