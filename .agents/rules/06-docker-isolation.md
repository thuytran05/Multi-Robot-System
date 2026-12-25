# Rule 06: Docker Isolation
- Always use Docker Compose project name `warehouse_amr_system`, dedicated bridge network `warehouse_amr_net`, dedicated named volumes, `ROS_DOMAIN_ID=77` (configurable), and ports `18080`/`15173`.
- NEVER stop, restart, or delete containers, images, networks, or volumes belonging to other projects (`airport_guide_backend`, `airport_guide_frontend`, `thirsty_ishizaka`, etc.).
- NEVER execute `docker system prune`, `docker volume prune`, or bulk cleanup commands.
- NEVER modify Docker daemon config, host GPU drivers, or host ROS setup.
- NEVER use `--privileged` or `--network=host` unless explicitly approved by the user.
