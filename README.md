# ME407 - Mechanical Engineering Design

[![Course](https://img.shields.io/badge/Course-ME407%20Design%20Project-blue.svg)](https://github.com/abdullahnb1/ME407)
[![Academic Term](https://img.shields.io/badge/Term-Fall%202026--2027-informational.svg)](https://github.com/abdullahnb1/ME407)
[![Team Size](https://img.shields.io/badge/Team-8%20Members-green.svg)](https://github.com/abdullahnb1/ME407#team-members--roles)
[![Repository](https://img.shields.io/badge/GitHub-abdullahnb1%2FME407-181717?logo=github)](https://github.com/abdullahnb1/ME407)

---

## 📖 Introduction to ME407

**ME407 (Mechanical Engineering Design)** is the capstone design project course in the Mechanical Engineering curriculum. The course serves as the culmination of undergraduate engineering training, requiring students to synthesize their multidisciplinary knowledge—spanning machine elements, thermodynamics, fluid mechanics, materials science, dynamics and controls, electronics, and manufacturing—into solving an open-ended, real-world engineering problem.

Throughout the term, design teams follow a rigorous, professional engineering design methodology:
1. **Information Gathering & Market/Patent Survey:** Analyzing state-of-the-art technologies and intellectual property landscape.
2. **Problem Definition & Engineering Specifications:** Formulating functional decomposition, customer requirements, constraints, and engineering metrics.
3. **Concept Generation & Morphological Analysis:** Brainstorming alternative concepts using structured design tools.
4. **Concept Evaluation & Selection:** Employing decision matrices (such as Pugh charts or AHP) to objectively select the optimal design architecture.
5. **Detailed Embodiment Design & Optimization:** Conducting rigorous mechanical/structural calculations, FEA, thermal/kinematic simulations, component selection, tolerance stacks, and design for manufacturing/assembly (DFMA).
6. **Hardware, Electronics & Firmware Integration:** Merging mechanical actuation with sensing, control circuitry, and embedded code.
7. **Prototyping, Validation & Demonstration:** Building functional mock-ups/prototypes, validating performance against target specifications, and presenting to faculty and industry evaluators.

---

## 🚀 Project Overview

> **Project Title:** Design of a Modular Omniwheel Autonomous Mobile Robot for Domestic Assistance and Indoor Transport  
> **Sponsor:** METU ROMER (Center for Robotics and Artificial Intelligence)  
> **Brief Description:** A low-profile, whisper-quiet holonomic autonomous vehicle featuring a standardized quick-release payload deck. Designed to seamlessly transition between an assistive robotic arm, a LiDAR/SLAM mapping unit, and a silent domestic courier ("getir-götür" platform) for household chores and elderly care.  
> **Detailed Proposal:** See [`00-Project Proposel/`](00-Project%20Proposel/) for the detailed proposals and specifications ([v1](00-Project%20Proposel/v1/) and [v2](00-Project%20Proposel/v2/)).

### Key Objectives
- [ ] Formulate omnidirectional kinematics and design 3D CAD chassis with a quick-release payload latching mechanism.
- [ ] Fabricate precision aluminum baseplate and rigid wheel mounts using ROMER and Department machining facilities.
- [ ] Implement closed-loop PID motor velocity control and inverse kinematics for 3-DOF planar mobility.
- [ ] Integrate Power Distribution Board (PDB) providing 5V, 12V, and 24V regulated rails for hot-swappable payloads.
- [ ] Validate autonomous obstacle navigation, quiet acoustic profile (< 48 dBA), and spill-resistant "getir-götür" liquid transport.

---

## 👥 Team Members & Roles

Our project team consists of **8 multidisciplinary engineers**. Each member takes ownership of a primary domain while collaborating across all phases of the design cycle:

| # | Name | Title / Primary Role | Key Responsibilities | GitHub / Contact |
|---|------|----------------------|----------------------|------------------|
| 1 | **Abdullah Naci Bodur** | Electronics, Power & Communication Lead | PDB & BMS design, regulated power rails, wiring harness, low-level microcontroller & autonomous bus integration | [@abdullahnb1](https://github.com/abdullahnb1) |
| 2 | **Ali Firas Ali Al-Bdaer** | Control Algorithms & Simulation Lead | Dynamic modeling, vehicle simulation in MATLAB/Gazebo, closed-loop PID motion control algorithms | *[Contact]* |
| 3 | **Zeynep Naz Alper** | Mechanism Design & Kinematics Lead | Forward/inverse kinematics for omnidirectional motion, transmission CAD, modular quick-release latching deck | *[Contact]* |
| 4 | **Onur Çelik** | Mechanical Design & Chassis Lead | Primary chassis framing, baseplate structure, physical packaging layout, CAD assembly hierarchy | *[Contact]* |
| 5 | **Hana Soliman** | Mechanical Design & Static Analysis Lead | Static FEA, payload mounting stress/deflection analysis, chassis load-bearing capacity and safety factor verification | *[Contact]* |
| 6 | **İlay Arpacıoğlu** | Autonomous Navigation & Vehicle Control Lead | High-level autonomous navigation, path planning (ROS2/micro-ROS), LiDAR/depth camera obstacle avoidance, SLAM | *[Contact]* |
| 7 | **Omar Atoui** | Thermal Management & Fluid Analysis Lead | Electronic enclosure heat dissipation, motor/battery thermal management, fluid dynamics for spill-resistant transport | *[Contact]* |
| 8 | **İrfan Eren Kalaycı** | Mechanical Design & Vibration Analysis Lead | Rigid wheel mounting brackets and hub assemblies, vibration analysis, structural integrity, DFMA | *[Contact]* |

*(Note: Roles and titles can be fine-tuned to match your team's specific distribution of tasks.)*

---

## 📂 Repository Structure

The repository is structured to organize all design phases, course submissions, and technical assets:

```text
ME407/
├── 00-Project Proposel/       # Project proposal packages (v1 detailed proposal & v2 topic proposal)
│   ├── v1/                    # Initial detailed project proposal (PDF, MD, TeX)
│   └── v2/                    # Sponsored project topic proposal (PDF, MD, TeX, Concept Render)
├── 1-Reports/                 # Formal course milestone reports
│   ├── R 1/                   # State-of-the-Art & Patent Survey Report
│   ├── R 2/                   # Problem Definition & Design Specifications
│   ├── R 3/                   # Project Planning & Management Report
│   ├── R 4/                   # Conceptual Design Report
│   ├── R 5/                   # Detailed Design Report
│   └── R 6/                   # Final Term Report & Executive Summary
├── 2-Workshops/               # Weekly workshop presentation slides and notes
│   ├── WS1/ to WS7/           # Workshop materials (Discussions, Brainstorming, Calculations)
├── 3-Images/                  # High-resolution renders, mock-up photos, diagrams
├── 4-Mechanics/               # Analytical calculations, FEA reports, stress analysis sheets
├── 5-Electronics/             # Circuit schematics, wiring diagrams, component datasheets
├── 6-Software/                # Source code, firmware, control scripts, data processing
├── 7-Cad Files/               # 3D models (STEP, SLDPRT, SLDASM), 2D drawings (DXF, PDF)
├── 8-Literature Survey/       # Academic papers, patents, datasheets, industry standards
├── 9-Meeting Minutes/         # Weekly team meeting minutes and action items
├── Project_Group_Member_Selection_Form.xlsx # Submitted selection and preference ranking form
├── ME407 Tentative Course Outline...pdf # Course syllabus and milestone schedule
├── .gitignore                 # Excludes CAD backups, OS junk, and temporary files
└── README.md                  # Project overview, team roster, and repository documentation
```

---

## 📅 Course Milestones & Deliverables

| Deliverable | Description | Due Date (Tentative) |
|-------------|-------------|----------------------|
| **Form**    | Project & Group Selection | 02 October 2026 |
| **R1**      | State-of-the-Art & Patent Survey Report | 23 October 2026 |
| **R2**      | Problem Definition & Design Specifications | 30 October 2026 |
| **R3**      | Project Planning and Management Report | 15 November 2026 |
| **R4**      | Conceptual Design Report | 04 December 2026 |
| **R2 & R3** | Revised Specifications & Planning | 18 December 2026 |
| **R5**      | Detailed Design Report | 03 January 2027 |
| **Final**   | Final Project Report | 10 January 2027 |
| **Demo**    | Final Presentations & Project Demonstration | 19–21 January 2027 |

---

## ⚙️ Collaboration & Git Guidelines

To maintain a smooth workflow among all 8 team members:
- **Branching Strategy:** Use feature branches for major additions (e.g. `feature/cad-chassis`, `feature/motor-controller`) and open Pull Requests before merging into `main`.
- **CAD File Management:** Large binary files (SolidWorks, Inventor, etc.) cannot be merged automatically. Coordinate through the team chat before modifying top-level assemblies. Export neutral `.STEP` or `.PDF` formats for sharing.
- **Commit Messages:** Use clear and descriptive commit prefixes:
  - `feat:` for new CAD parts, schematics, or software features
  - `docs:` for report updates and documentation
  - `fix:` for calculation or schematic corrections
  - `refactor:` for reorganization of files or models
