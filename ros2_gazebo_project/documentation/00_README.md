# Viva Preparation Index

## Files in This Folder

| # | File | What It Covers |
|---|------|---------------|
| 01 | `01_PROJECT_OVERVIEW.md` | Big picture — architecture, tech stack, system diagram |
| 02 | `02_CONVEYOR_CONTROL_EXPLAINED.md` | How the conveyor works |
| 03 | `03_PYTHON_CODE_EXPLAINED.md` | Line-by-line breakdown of the Python code |
| 04 | `04_VIVA_QA.md` | Predicted Q&A pairs with full answers |
| 05 | `05_FILE_STRUCTURE.md` | What every file in the project does |
| 06 | `06_KEY_CONCEPTS.md` | Technical terms and terminology |
| 07 | `07_CHALLENGES_AND_SOLUTIONS.md` | Problems faced and solutions |
| 08 | `08_HOW_TO_RUN_AND_DEMO.md` | Commands to run and demonstration instructions |
| 09 | `09_COORDINATE_FRAMES.md` | Frame transforms and Z-height calculations |

## Study Order (Recommended)

1. Start with `01_PROJECT_OVERVIEW.md` — understand the big picture
2. Then read `02_CONVEYOR_CONTROL_EXPLAINED.md` — how the conveyor works
3. Then read `03_PYTHON_CODE_EXPLAINED.md` — detailed code walkthrough
4. Practice with `04_VIVA_QA.md` — Q&A preparation
5. Review `06_KEY_CONCEPTS.md` — terminology and definitions
6. Read `07_CHALLENGES_AND_SOLUTIONS.md` — problems solved
7. Skim `05_FILE_STRUCTURE.md` — repository layout
8. Memorize `09_COORDINATE_FRAMES.md` — mathematical formulas and heights
9. Practice `08_HOW_TO_RUN_AND_DEMO.md` — execution steps

## Key Points to Remember

1. **Conveyor Control:** The conveyor belt is static in the physics engine. Block movement is animated programmatically using the `set_entity_state` service.
2. **Vision Feedback:** The camera actively detects and verifies block positions in the pickup zone before triggering gripper actions.
3. **Trajectory Optimization:** Joint angles are wrapped to their nearest representation to prevent branch-jumping and planning timeouts.
