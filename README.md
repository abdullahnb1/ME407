# ME407 - Mechanical Engineering Design

[![Course](https://img.shields.io/badge/Course-ME407%20Design%20Project-blue.svg)](file:///home/nacib/Desktop/ME407)
[![Academic Term](https://img.shields.io/badge/Term-Fall%202026--2027-informational.svg)](file:///home/nacib/Desktop/ME407)
[![Team Size](https://img.shields.io/badge/Team-8%20Members-green.svg)](file:///home/nacib/Desktop/ME407#team-members--roles)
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

> **Project Title:** *[Insert Your Project Title Here]*  
> **Brief Description:** *[Insert a 2-3 sentence executive summary of the device or system your team is designing and building this term.]*

### Key Objectives
- [ ] Define precise engineering requirements and functional specifications.
- [ ] Complete comprehensive CAD modeling and structural/thermal simulations.
- [ ] Develop control software, electrical schematics, and sensor integration.
- [ ] Fabricate, assemble, and test the physical prototype.
- [ ] Deliver all intermediate reports (R1–R5), workshops (WS1–WS7), and the Final Project Demonstration.

---

## 👥 Team Members & Roles

Our project team consists of **8 multidisciplinary engineers**. Each member takes ownership of a primary domain while collaborating across all phases of the design cycle:

| # | Name | Title / Primary Role | Key Responsibilities | GitHub / Contact |
|---|------|----------------------|----------------------|------------------|
| 1 | **Abdullah Naci Bodur** | Project Manager & Systems Integration Lead | Project scheduling, milestone tracking, team coordination, system architecture, budget management | [@abdullahnb1](https://github.com/abdullahnb1) |
| 2 | *[Team Member 2]* | Mechanical Design & CAD Lead | 3D CAD modeling, assembly hierarchy, GD&T, exploded views, and technical drawings | *[GitHub / Email]* |
| 3 | *[Team Member 3]* | Structural & Kinematics Engineer | Finite Element Analysis (FEA), stress/strain verification, kinematic and dynamic motion analysis | *[GitHub / Email]* |
| 4 | *[Team Member 4]* | Electronics & Actuation Lead | Motor and actuator selection, power management, sensor interfacing, PCB design & wiring harnesses | *[GitHub / Email]* |
| 5 | *[Team Member 5]* | Software & Embedded Controls Engineer | Microcontroller programming, firmware development, control algorithms, telemetry and UI | *[GitHub / Email]* |
| 6 | *[Team Member 6]* | Manufacturing & Prototyping Lead | Material selection, rapid prototyping (3D printing, laser cutting), machining plan, DFMA | *[GitHub / Email]* |
| 7 | *[Team Member 7]* | Quality, Testing & Safety Engineer | Failure Mode and Effects Analysis (FMEA), hazard analysis, test bench setup, experimental verification | *[GitHub / Email]* |
| 8 | *[Team Member 8]* | Documentation & Research Lead | Patent analysis, literature survey, standard compliance, report compilation and formatting | *[GitHub / Email]* |

*(Note: Roles and titles can be fine-tuned to match your team's specific distribution of tasks.)*

---

## 📂 Repository Structure

The repository is structured to organize all design phases, course submissions, and technical assets:

```text
ME407/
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
