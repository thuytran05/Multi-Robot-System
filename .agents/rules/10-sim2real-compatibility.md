# Rule 10: Sim2Real Compatibility
- Keep robot topic and frame contracts identical between simulation (`mode:=sim`), lightweight mode (`mode:=light`), and real hardware (`mode:=real`).
- Every unverified physical robot parameter MUST be configurable in YAML/Xacro and tagged `SIMULATION_ASSUMPTION` in `HARDWARE_SPEC.md`.
- In Phases 0–7: NEVER flash firmware, open real serial ports, or command real motors. Prepare clean templates and `docs/HARDWARE_MIGRATION.md` only.
