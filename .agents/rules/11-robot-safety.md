# Rule 11: Robot Safety
- Enforce local obstacle/collision prevention, velocity command timeout watchdog (`<= 0.5 s` active zeroing), and fleet heartbeat monitoring.
- On central server disconnect: reject new tasks, execute controlled safe-stop, and ensure server keeps the robot's last occupied zone locked.
- Provide `Stop Robot` and `Stop Fleet` controls explicitly labeled as `SOFTWARE_STOP` (never claim compliance with physical SIL/PL hardware E-stop).
- Safety priority strictly outweighs throughput.
